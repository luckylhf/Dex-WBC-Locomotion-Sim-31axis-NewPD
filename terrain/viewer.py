"""Inspect the 31-axis course layout or replay a recorded physical crossing."""
import argparse
import json
from pathlib import Path
import time
import tempfile

import mujoco as mj
import mujoco.viewer
import numpy as np

from gait import contract, dt
from realtime.appearance import robot_view_options
from terrain.course import COURSES, FAMILY, SCENES, CourseReference, surfaces, world


def camera(cam, xyz, distance):
    cam.lookat[:] = xyz
    cam.distance = distance
    cam.azimuth = 115
    cam.elevation = -33


def walk(model, course, weights_path, seed, row):
    from terrain.rollout import Episode
    from terrain.run import load_weights

    weights=load_weights(weights_path,course)
    ref=CourseReference(model,course,row=row)
    display=mj.MjData(model)
    with tempfile.TemporaryDirectory() as folder:
        episode=Episode(model,ref,Path(folder)/'reference.npz')
        with mujoco.viewer.launch_passive(model,display,show_left_ui=False,show_right_ui=False) as view:
            with view.lock():
                robot_view_options(view.opt)
            camera(view.cam,ref.p[0]+[.55,0.,-.45],3.45)
            view.cam.azimuth,view.cam.elevation=125,-22
            while view.is_running():
                start=time.monotonic()

                def show(data):
                    if not view.is_running():
                        raise InterruptedError
                    delay=start+data.time-time.monotonic()
                    if delay>0:
                        time.sleep(delay)
                    with view.lock():
                        display.qpos[:]=data.qpos
                        display.qvel[:]=data.qvel
                        display.ctrl[:]=data.ctrl
                        display.time=data.time
                        mj.mj_forward(model,display)
                    view.sync()

                try:
                    result=episode.run(weights,seed,on_frame=show)
                except InterruptedError:
                    return
                print(f"{course}: {result['elapsed_s']:.2f} s, {result['end']}; restarting preview",flush=True)
                time.sleep(.8)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--replay',type=Path)
    group.add_argument('--course',choices=COURSES)
    parser.add_argument('--scene',choices=SCENES,help='Build this obstacle family as a separate MuJoCo world')
    parser.add_argument('--image',type=Path,help='Save the initial camera view as a PNG')
    parser.add_argument('--walk',action='store_true',help='Run the live controller repeatedly until the window closes')
    parser.add_argument('--weights',type=Path,help='Terrain feedback weights for live walking')
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--row',type=int,default=2)
    args=parser.parse_args()
    if args.walk and (args.image or args.replay):
        parser.error('Choose either live walking, a static image or a recorded replay')
    q=None
    course=args.course
    if args.replay:
        with np.load(args.replay,allow_pickle=False) as trace:
            if str(trace['policy_sha256'])!=contract['policy_sha256']:
                parser.error('Trajectory policy does not match this package')
            q=trace['qpos']
            if 'terrain_course' in trace:
                course=str(trace['terrain_course'])
        # Traces made before the four scenes were split stored their course in the adjacent report.
        report=args.replay.with_name('metrics.json')
        if not course and report.is_file():
            course=json.loads(report.read_text()).get('course')
    if course and (course not in FAMILY or (args.scene and FAMILY[course]!=args.scene)):
        parser.error('The course does not belong to this scene')
    family=args.scene or FAMILY.get(course)
    if args.walk and not family:
        family='rough-tiles'
    course=course or SCENES[family or 'rough-tiles'][0]
    if args.seed<0 or args.row<1 or (course=='piles' and args.row>4) or (course=='rough-tiles' and args.row>8):
        parser.error('Seed or terrain row out of range')
    m=world(family)
    m.vis.map.znear=.001
    if args.walk:
        walk(m,course,args.weights,args.seed,args.row)
        return
    d=mj.MjData(m)
    if q is not None:
        if q.ndim!=2 or q.shape[1]!=m.nq or not len(q):
            parser.error('Expected a 31-axis terrain trajectory')
        d.qpos[:]=q[0]
        look=d.qpos[:3].copy()
        distance=3.4
    else:
        lane=surfaces(m,course,args.row)
        mj.mj_resetDataKeyframe(m,d,0)
        d.qpos[:2]=[min(g.x-g.half for g in lane)-.45,np.mean([g.y for g in lane])]
        if family:
            courses=(course,) if args.course else SCENES[family]
            shown=[g for selected in courses for g in surfaces(m,selected,args.row)]
            left=min(g.x-g.half for g in shown)
            right=max(g.x+g.half for g in shown)
            look=[.5*(left+right), np.mean([min(g.y for g in shown),max(g.y for g in shown)]), .45]
            if not args.course and family in ('piles','rough-tiles'):
                look[1]=0.
            distance=12. if len(courses)>1 else 7.3
        else:
            look,distance=[36.,0.,.35],29.
    mj.mj_forward(m,d)
    if args.image:
        from PIL import Image
        cam=mj.MjvCamera()
        camera(cam,look,distance)
        if not args.replay and not family:
            cam.azimuth,cam.elevation=105,-44
        with mj.Renderer(m,height=740,width=1440) as renderer:
            renderer.update_scene(d,cam,robot_view_options())
            renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0
            Image.fromarray(renderer.render()).save(args.image)
        return
    with mujoco.viewer.launch_passive(m,d) as v:
        with v.lock():
            robot_view_options(v.opt)
        camera(v.cam,look,distance)
        start=time.monotonic()
        while v.is_running():
            if q is not None:
                frame=min(int((time.monotonic()-start)/dt),len(q)-1)
                with v.lock():
                    d.qpos[:]=q[frame]
                    mj.mj_forward(m,d)
                    v.cam.lookat[:]=d.qpos[:3]
            v.sync()
            time.sleep(dt)


if __name__=='__main__':
    main()
