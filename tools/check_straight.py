"""Measure one uninterrupted stand, forward command and stop per speed in native MuJoCo."""
import argparse
import json
from pathlib import Path

import numpy as np

from gait import dt, model_identity
from realtime import carry_viewer, hand_viewer
from realtime.carry_load_report import evaluate as evaluate_transfer

SPEEDS = (.10, .15, .20, .25, .30, .35, .40)


def measure(session, out, speed, start, walk, stop):
    end = start + walk + stop
    for _ in range(round(end / dt) + 1):
        session.poll_input()
        session.tick()
        if session.failed:
            break
    session.save()
    result = dict(speed_mps=speed, completed=not session.failed,
                  physics_resets=session.resets, nonfoot_contacts=session.measures.body_steps,
                  foot_rubs=session.measures.rub_steps, **model_identity)
    pose = np.asarray(session.poses)
    if hasattr(session, 'fixture'):
        result.update(grip_max_mm=float(np.max(np.asarray(session.errors)[:, :, 0]) * 1000),
                      box_contacts=session.measures.box_contact_steps,
                      box_ground=session.measures.box_ground_steps)
        if session.fixture is not None and len(pose) > round(start / dt):
            result['transfer'] = evaluate_transfer(out, walk_start=start)
    if not session.failed:
        def center(t):
            return pose[round(t/dt):round((t+1)/dt), :2].mean(axis=0)
        # Average a bilateral gait cycle. The commanded straight line is the world X axis.
        origin = center(start - 1)
        first = center(start + 3)
        last = center(start + walk - 1)
        vx, vy = (last - first) / (walk - 4)
        track = np.array([center(t) for t in np.arange(start, start + walk, .5)]) - origin
        final = center(end - 1)
        feet = np.asarray(session.rows)[-50:, 12:18].reshape(-1, 2, 3).mean(axis=0)
        w, x, y, z = pose[-1, 3:7]
        yaw = np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        ankle_gap = abs((feet[0,:2]-feet[1,:2]) @ [np.cos(yaw), np.sin(yaw)])
        result.update(final_ankle_gap_m=float(ankle_gap), vx_mps=float(vx), speed_error_mps=float(vx-speed), vy_mps=float(vy),
                      max_cross_track_m=float(np.max(np.abs(track[:, 1]))),
                      parked_drift_m=float(np.linalg.norm(final-center(end-2))),
                      end_position_m=(final-origin).tolist())
        result['speed_tracking_passed'] = bool(abs(vx - speed) <= .025 and abs(vy) <= .025)
        result['park_drift_passed'] = result['parked_drift_m'] <= .025
    (out/'straight.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode', choices=('hand','empty','1kg','transfer-10kg'), required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--speeds', type=float, nargs='+', default=SPEEDS)
    p.add_argument('--start', type=float, help='Seconds standing before the forward command.')
    p.add_argument('--walk', type=float, default=10.)
    p.add_argument('--stop', type=float, default=6.)
    args = p.parse_args()
    if args.start is None:
        args.start = 12. if args.mode == 'transfer-10kg' else 3.
    if args.walk < 6 or args.stop < 5 or args.start < (10 if args.mode == 'transfer-10kg' else 1):
        p.error('Allow enough time for standing, tracking and parking measurements.')
    if len(set(args.speeds)) != len(args.speeds) or any(not .10 <= v <= .40 for v in args.speeds):
        p.error('Use distinct forward speeds in [0.10, 0.40] m/s.')
    args.out.mkdir(parents=True, exist_ok=False)
    scores = []
    for speed in args.speeds:
        out = args.out / str(speed)
        script = f'{args.start}:{speed},{args.start+args.walk}:0'
        argv = ['--out', str(out), '--headless', '--script', script]
        if args.mode == 'hand':
            session = hand_viewer.Session(hand_viewer.argument_parser().parse_args(argv))
        else:
            session = carry_viewer.make_session(carry_viewer.argument_parser().parse_args(
                argv + ['--preset', args.mode]))
        scores.append(measure(session, out, speed, args.start, args.walk, args.stop))
        del session
    (args.out/'scores.json').write_text(json.dumps(scores, indent=2, allow_nan=False)+'\n')
    if any(not row['completed'] or not row.get('speed_tracking_passed') or not row.get('park_drift_passed')
           or row['physics_resets'] or row['nonfoot_contacts'] or row['foot_rubs']
           or row.get('box_contacts') or row.get('transfer', {}).get('passed') is False for row in scores):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
