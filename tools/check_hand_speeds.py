"""Exercise every bare-robot keyboard rung and command handoff in native MuJoCo."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from itertools import combinations
import multiprocessing
from pathlib import Path

import numpy as np

from gait import contract, dt
from realtime import hand_viewer
from realtime.omni_report import cycles
from realtime.viewer_common import Teleop


ZERO = (0., 0., 0.)
DIRECTIONS = (('forward', 0, 1), ('backward', 0, -1), ('left', 1, 1),
              ('right', 1, -1), ('ccw', 2, 1), ('cw', 2, -1))


def cases():
    singles, ladders = {}, {}
    for name, axis, sign in DIRECTIONS:
        speeds = sorted(abs(speed) for speed in Teleop.LADDERS[axis] if speed * sign > 0)
        commands = []
        for speed in speeds:
            command = [0., 0., 0.]
            command[axis] = sign * speed
            commands.append(command)
            # 55 s gives the initial weight shift and at least 100 actual footfalls.
            singles[f'{name}-{speed:.2f}'] = [(3., command), (58., ZERO)]
        sequence = commands + list(reversed(commands[:-1]))
        ladders[f'{name}-ladder'] = [(3. + 8*i, cmd) for i, cmd in enumerate(sequence)]
        ladders[f'{name}-ladder'].append((3. + 8*len(sequence), ZERO))
    swaps = {
        'fore-aft': [(.4, 0, 0), (-.3, 0, 0), (.1, 0, 0)],
        'left-right': [(0, .3, 0), (0, -.3, 0), (0, .05, 0)],
        'turn-reverse': [(0, 0, .45), (0, 0, -.45), (0, 0, .15)],
        'cross-axis': [(.3, 0, 0), (0, -.3, 0), (0, 0, -.45), (-.3, 0, 0),
                       (0, .3, 0), (0, 0, .45), ZERO, (.4, 0, 0)],
        'diagonal': [(.15, .10, 0), (.30, -.15, 0), (-.15, .10, 0), (-.20, -.15, 0)],
        'arc': [(.15, 0, .15), (.30, 0, -.30), (-.15, 0, -.15), (0, .15, .30), (0, -.15, -.30)],
        'diagonal-max': [(.40, .30, 0), (.40, -.30, 0), (-.30, .30, 0), (-.30, -.30, 0)],
        'arc-max': [(.40, 0, .45), (-.30, 0, -.45), (0, .30, -.45), (0, -.30, .45)],
        'three-axis-max': [(.40, .30, .45), (.40, -.30, -.45), (-.30, .30, -.45), (-.30, -.30, .45)],
        'three-axis': [(.10, .05, .15), (.20, -.10, -.30), (-.15, .10, -.15)],
    }
    mixed = {name: [(3. + 12*i, cmd) for i, cmd in enumerate(seq)] +
                   [(3. + 12*len(seq), ZERO)] for name, seq in swaps.items()}
    # Exact original right-key timings at 50 Hz, followed by parking.
    mixed['right-key-replay'] = [(n*dt, (0., -speed, 0.)) for n, speed in
                                 ((38, .05), (49, .10), (116, .15), (125, .20),
                                  (782, .25), (794, .30), (1050, 0.))]
    # A -> B -> A exercises both directions of each handoff without stopping.
    switches = {}
    for level in ('low', 'mid', 'high'):
        rungs = {}
        for name, axis, sign in DIRECTIONS:
            speeds = sorted(abs(v) for v in Teleop.LADDERS[axis] if v*sign > 0)
            index = {'low': 0, 'mid': len(speeds)//2, 'high': -1}[level]
            command = [0., 0., 0.]
            command[axis] = sign * speeds[index]
            rungs[name] = command
        for first, second in combinations(rungs, 2):
            switches[f'switch-{level}-{first}-{second}'] = [
                (3., rungs[first]), (12., rungs[second]), (21., rungs[first]), (30., ZERO)]
    return {**singles, **ladders, **mixed, **switches}


def summarize(session, schedule, end):
    pose = np.asarray(session.poses)
    w, x, y, z = pose[:, 3:7].T
    yaw = np.unwrap(np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))
    path = np.column_stack((pose[:, :2], yaw))
    events = cycles(np.asarray(session.rows), yaw)
    ik = session.preview.ik
    leg = np.concatenate(ik.legs)
    reference = np.asarray(session.preview.joints[:len(pose)])
    target = np.asarray(session.targets)
    measured = pose[:, session.plant.qadr]
    right = contract['joint_names'].index('hip_pitch_r_joint')

    def delta(q):
        return np.abs(np.diff(q, axis=0))

    def degrees(q):
        return float(np.rad2deg(delta(q).max(initial=0.)))

    def center(t):
        first = round(t/dt)
        return path[first:first + round(1/dt)].mean(axis=0)

    complete = len(pose) == round(end/dt) + 1 and not session.failed
    segments = []
    for (start, cmd), (stop, _) in zip(schedule, schedule[1:]):
        if not any(cmd) or stop-start < 5 or stop > len(pose)*dt:
            continue
        # One-second bilateral-cycle means, expressed in the commanded heading.
        velocity = (center(stop-1) - center(start+3)) / (stop-start-4)
        # The previous turn finishes its committed footstep after the keypress.
        # Use the settled straight reference heading at the start of scoring.
        heading = session.preview.angles[round((start+3)/dt)]
        cs, sn = np.cos(heading), np.sin(heading)
        fixed_xy = velocity[:2] @ np.array([[cs, -sn], [sn, cs]])
        ix = np.arange(round((start+3)/dt), round((stop-1)/dt))
        local_yaw = (yaw[ix] + yaw[ix+1]) * .5
        cs, sn = np.cos(local_yaw), np.sin(local_yaw)
        vx, vy = ((pose[ix+1,:2] - pose[ix,:2])/dt).T
        body_xy = [float(np.mean(cs*vx + sn*vy)), float(np.mean(-sn*vx + cs*vy))]
        actual = [*(body_xy if cmd[2] else fixed_xy), float(velocity[2])]
        steps = [e for e in events if start <= e['land_s'] < stop]
        planned = [b for b in session.preview.blocks if b.kind == 'walk' and
                   b.start*dt >= start and b.end*dt <= stop+1e-9]
        cross_track = None
        turn_radius = None
        if (sum(v != 0 for v in cmd) == 1):
            origin = center(max(0., start-1))[:2]
            offsets = np.asarray([center(t)[:2]-origin for t in np.arange(start, stop, .5)])
            if cmd[2]:
                turn_radius = float(np.linalg.norm(offsets, axis=1).max())
            else:
                normal = ([-np.sin(heading), np.cos(heading)] if cmd[0] else
                          [np.cos(heading), np.sin(heading)])
                cross_track = float(np.max(np.abs(offsets @ normal)))
        segments.append(dict(max_cross_track_m=cross_track, max_turn_translation_m=turn_radius,
                             start_s=start, stop_s=stop, command=cmd, actual=actual,
                             world_velocity=velocity.tolist(), body_velocity_xy=body_xy,
                             error=(np.asarray(actual)-cmd).tolist(), physical_steps=len(steps),
                             planned_steps=len(planned), repeated_feet=sum(a['foot']==b['foot']
                             for a,b in zip(steps,steps[1:]))))
    clearance = np.asarray(session.clearance)
    return dict(completed=complete, sim_s=round(session.data.time, 3), resets=session.resets,
                nonfoot_contacts=session.measures.body_steps, foot_rubs=session.measures.rub_steps,
                ankle_crossings=int((clearance[:, 2]<=0).sum()), min_pelvis_m=float(pose[:,2].min()),
                max_swing_lift_m=max((e['lift_m'] for e in events), default=0.),
                max_leg_feedback_step_ratio=float((delta(measured[:,leg])/ik.frame_step[leg]).max(initial=0.)),
                max_reference_height_error_m=float(np.max(np.abs(np.asarray(session.preview.positions)[:,2]
                                                                - ik.neutral_height))),
                max_leg_ref_step_ratio=float((delta(reference[:,leg])/ik.frame_step[leg]).max(initial=0.)),
                leg_max_step_deg=[degrees(q[:,leg]) for q in (reference,target,measured)],
                right_hip_max_step_deg=[degrees(q[:,right]) for q in (reference,target,measured)],
                stop_drift_m=float(np.linalg.norm((center(end-1)-center(end-2))[:2])) if complete else None,
                stop_yaw_drift_deg=float(abs(np.rad2deg((center(end-1)-center(end-2))[2]))) if complete else None,
                final_phase=session.stages[-1], segments=segments)


def run(job):
    name, schedule, out = job
    folder = out / name
    end = schedule[-1][0] + 6.
    script = ','.join(f'{t}:' + '/'.join(map(str,c)) for t,c in schedule)
    replay_keys = name == 'right-key-replay'
    if replay_keys:
        script = ''
    args = hand_viewer.argument_parser().parse_args(['--headless', '--script', script, '--out', str(folder)])
    session = hand_viewer.Session(args)
    key_frames = {round(t/dt): c for t, c in schedule} if replay_keys else {}
    for frame in range(round(end/dt)+1):
        if frame in key_frames:
            glfw = session.teleop.glfw
            session.teleop.key_callback(glfw.KEY_D if any(key_frames[frame]) else glfw.KEY_SPACE)
        session.poll_input()
        session.tick()
        if session.failed:
            break
    row = summarize(session, schedule, end)
    row.update(name=name, command_schedule=schedule)
    if replay_keys:
        recorded = [(c['frame'], tuple(c['command'])) for c in session.command_log]
        expected = [(round(t/dt), tuple(c)) for t, c in schedule]
        if recorded != expected:
            raise AssertionError(f'Right-key replay diverged: {recorded}')
        leg = np.concatenate(session.preview.ik.legs)
        np.savez_compressed(folder/'leg_trace.npz', time_s=session.timeline,
                            joint_names=np.asarray(contract['joint_names'])[leg],
                            requested=np.asarray(session.requested),
                            reference_rad=np.asarray(session.preview.joints[:len(session.poses)])[:,leg],
                            policy_target_rad=np.asarray(session.targets)[:,leg],
                            measured_rad=np.asarray(session.poses)[:,session.plant.qadr[leg]])
    single = name.rsplit('-', 1)[-1][0].isdigit()
    failures = []
    if (not row['completed'] or row['resets'] or row['foot_rubs'] or row['nonfoot_contacts']
            or row['ankle_crossings'] or row['final_phase'] != 'stand'):
        failures.append('contact, completion or final stance')
    if row['max_leg_ref_step_ratio'] > 1.00001 or row['max_reference_height_error_m'] > 1e-6:
        failures.append('IK velocity limit or neutral height')
    if row['max_leg_feedback_step_ratio'] > 1.00001:
        failures.append('observed leg speed above joint limit')
    if name == 'right-key-replay' and row['right_hip_max_step_deg'][0] > 8.:
        failures.append('right hip replay reference jump')
    if single and (len(row['segments']) != 1 or row['segments'][0]['physical_steps'] < 100 or
                   row['segments'][0]['planned_steps'] < 100 or row['segments'][0]['repeated_feet']):
        failures.append('100 alternating steps')
    if row['completed'] and (row['stop_drift_m'] > .025 or row['stop_yaw_drift_deg'] > .5):
        failures.append('parking drift')
    row['motion_failures'] = failures
    row['tracking_failures'] = [
        i for i,s in enumerate(row['segments'])
        if np.any(np.abs(s['error']) > [.025,.025,.035])]
    (folder/'metrics.json').write_text(json.dumps(row, indent=2, allow_nan=False)+'\n')
    print(f"{name}: {row['sim_s']}s, motion={failures}, tracking={row['tracking_failures']}",flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--case', nargs='+', choices=cases())
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    jobs = [(k,v,args.out) for k,v in cases().items() if not args.case or k in args.case]
    with ProcessPoolExecutor(args.workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        rows = list(pool.map(run, jobs))
    (args.out/'summary.json').write_text(json.dumps(rows, indent=2, allow_nan=False)+'\n')
    if any(r['motion_failures'] or r['tracking_failures'] for r in rows):
        raise SystemExit(1)


if __name__ == '__main__':
    main()

