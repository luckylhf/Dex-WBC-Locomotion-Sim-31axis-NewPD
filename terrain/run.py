"""Native MuJoCo terrain training and held-out evaluations for the 31-axis WBC."""
import argparse
import hashlib
import json
from pathlib import Path
import tempfile

import numpy as np

from gait import contract
from terrain.course import COURSES, FAMILY, SCENES, CourseReference, scene_file, terrain_digest, world
from terrain.rollout import Episode, FEATURES, JOINTS, SHAPE


def metadata():
    return dict(format=2, policy_sha256=contract['policy_sha256'],
                scene_sha256={f:hashlib.sha256(scene_file(f).read_bytes()).hexdigest() for f in SCENES},
                joints=list(JOINTS), features=list(FEATURES))


def write_json(path, obj):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n')
    tmp.replace(path)


def load_weights(path, course):
    if path is None:
        return np.zeros(SHAPE)
    data = json.loads(path.read_text())
    expected=metadata()
    family=FAMILY[course]
    if data.get('format')==1:
        matches_scene=data.get('terrain_sha256')==terrain_digest()
    else:
        matches_scene=(data.get('format')==expected['format'] and
                       data.get('scene_sha256',{}).get(family)==expected['scene_sha256'][family])
    if not matches_scene or any(data.get(k)!=expected[k] for k in ('policy_sha256','joints','features')):
        raise ValueError('Residual checkpoint does not match the terrain and controller')
    w = np.asarray(data['weights'][course],dtype=float)
    if w.shape!=SHAPE or not np.isfinite(w).all():
        raise ValueError('Invalid residual actor weights')
    return w


def train(episodes, weights, args, course_dir, rng):
    # Paired parameter exploration. Each candidate sees the same initial states on both
    # phases. Keep the incumbent whenever no candidate improves the combined return.
    log = []
    def score(w, seed):
        return float(np.mean([e.run(w,seed)['score'] for e in episodes]))
    for generation in range(args.generations):
        seed = args.seed+generation+1
        current = best = score(weights,seed)
        winner = weights
        rewards = []
        for _ in range(args.directions):
            delta = rng.normal(0.,args.sigma,SHAPE)
            for candidate in (weights+delta,weights-delta):
                reward = score(candidate,seed)
                rewards.append(reward)
                if reward > best:
                    best, winner = reward, candidate
        weights = winner
        log.append(dict(generation=generation+1, seed=seed, incumbent=current,
                        selected=best, candidate_returns=rewards))
        write_json(course_dir/'training.json',log)
        write_json(course_dir/'checkpoint.json',metadata() | {'weights':{episodes[0].ref.course:weights.tolist()}})
        print(f'{episodes[0].ref.course} generation {generation+1}: {current:.3f} -> {best:.3f}',flush=True)
    return weights


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('train','eval'))
    parser.add_argument('out',type=Path)
    parser.add_argument('--scene',choices=SCENES,help='Run only the courses in this isolated scene')
    parser.add_argument('--course',nargs='+',choices=COURSES)
    parser.add_argument('--row',type=int,default=2,help='First shallow-tile row (1-8), or round pile row (1-4)')
    parser.add_argument('--part',choices=('full','down'),default='full',
                        help='Evaluate a full crossing or start on the descent of a stair/ramp')
    parser.add_argument('--weights',type=Path,help='Continue or evaluate a terrain checkpoint')
    parser.add_argument('--generations',type=int,default=5)
    parser.add_argument('--directions',type=int,default=4,help='Number of paired perturbation directions per generation')
    parser.add_argument('--sigma',type=float,default=.33,help='Parameter exploration standard deviation')
    parser.add_argument('--seed',type=int,default=31,help='Training perturbations and initial-state seeds')
    parser.add_argument('--test-seed',type=int,default=31001,help='First held-out initial-state seed')
    parser.add_argument('--trials',type=int,default=2,help='Held-out full crossings per course')
    args=parser.parse_args()
    if args.course is None:
        args.course=list(SCENES[args.scene] if args.scene else COURSES)
    if args.scene and any(FAMILY[c]!=args.scene for c in args.course):
        parser.error('Selected course does not belong to the selected scene')
    if min(args.generations,args.directions,args.trials,args.row)<1 or args.seed<0 or args.test_seed<0:
        parser.error('Counts and row must be positive, seeds nonnegative')
    if ('piles' in args.course and args.row>4) or ('rough-tiles' in args.course and args.row>8):
        parser.error('Row outside the selected terrain')
    if not np.isfinite(args.sigma) or args.sigma<=0:
        parser.error('Sigma must be finite and positive')
    if len(set(args.course))!=len(args.course):
        parser.error('Select each course only once')
    if args.part=='down' and (args.mode!='eval' or any(not c.startswith(('stairs','ramp')) for c in args.course)):
        parser.error('--part down is for evaluation on stairs and ramps')
    test_seeds = list(range(args.test_seed,args.test_seed+args.trials))
    if args.mode=='train' and set(test_seeds).intersection(range(args.seed+1,args.seed+args.generations+1)):
        parser.error('Use distinct training and evaluation seeds')
    initial = {c:load_weights(args.weights,c) for c in args.course}
    args.out.mkdir(parents=True,exist_ok=False)
    write_json(args.out/'config.json',{k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()})
    summary, descents, learned = [], [], {}
    family=None
    with tempfile.TemporaryDirectory() as tmp:
        for course in args.course:
            if FAMILY[course]!=family:
                family=FAMILY[course]
                model=world(family)
            cd = args.out/course
            cd.mkdir()
            parts = [args.part]
            if args.mode=='train' and course.startswith(('stairs-','ramp-')):
                parts.append('down')
            episodes=[]
            for part in parts:
                ref=CourseReference(model,course,part,args.row)
                episodes.append(Episode(model,ref,Path(tmp)/f'{course}-{part}.npz'))
            full = episodes[0]
            w = initial[course]
            if args.mode=='train':
                # Record the baseline and selected actor on identical held-out starts.
                for seed in test_seeds:
                    full.run(w,seed,cd/f'before-{seed}')
                rng=np.random.default_rng(np.random.SeedSequence([args.seed,COURSES.index(course)]))
                w=train(episodes,w,args,cd,rng)
                learned[course]=w.tolist()
                write_json(args.out/'checkpoint.json',metadata() | {'weights':learned})
            for seed in test_seeds:
                r=full.run(w,seed,cd/f'trial-{seed}')
                summary.append(r)
                print(f"{course} seed {seed}: {r['end']}, loaded {len(r['support_sequence'])}/{len(r['required'])}, {r['elapsed_s']} s",flush=True)
                if len(episodes)>1:
                    descents.append(episodes[1].run(w,seed,cd/f'down-trial-{seed}'))
            write_json(args.out/'summary.json',summary)
            if descents:
                write_json(args.out/'descent-summary.json',descents)
    if args.mode=='eval' and not all(r['passed'] for r in summary):
        raise SystemExit(1)


if __name__=='__main__':
    main()
