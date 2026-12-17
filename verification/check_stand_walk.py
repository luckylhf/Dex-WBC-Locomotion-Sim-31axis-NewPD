"""Run from package root via python -m verification.check_stand_walk [case].
MuJoCo only. No ROS nodes, motor publishing, joystick, or physical SPT interface.
The common prelude approximates support transfer, not the on-board ZERO trajectory.
"""
import json
import sys
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from gait import contract
from real_wbc.control import HardwareCycle, JointCommand, JointState, WalkingPolicy, ZERO
from ros_sim import suspension

DIRECTIONS = {'forward': (1, 0), 'backward': (-1, 0), 'left': (0, 1), 'right': (0, -1)}
CASES = {'stand': (60, [])}
for speed in (.05, .10):
    for name, (x, y) in DIRECTIONS.items():
        CASES[f'{name}{round(speed*100):02}'] = (18, [(6, 11, (x*speed, y*speed, 0.))])
CASES['sequence'] = (54, [(6+11*i, 11+11*i, (x*.1, y*.1, 0.))
                         for i, (x, y) in enumerate(DIRECTIONS.values())])


CASES['slow_sequence'] = (54, [(6+11*i, 11+11*i, (x*.05, y*.05, 0.))
                              for i, (x, y) in enumerate(DIRECTIONS.values())])
CASES['short_reverse_order'] = (47, [(6+9*i, 9+9*i, (x*.1, y*.1, 0.))
                                    for i, (x, y) in enumerate(reversed(list(DIRECTIONS.values())))])


CASES.update(ccw15=(18, [(6, 11, (0., 0., .15))]),
             cw15=(18, [(6, 11, (0., 0., -.15))]))


# Releasing the joystick one half-second step earlier swaps the gathering foot.
for _case in ('forward10', 'backward10', 'left10', 'right10', 'ccw15', 'cw15'):
    CASES[_case + '_alt'] = (18, [(6, 10.5, CASES[_case][1][0][2])])


def contacts(model, data, floor, feet, forward, origin):
    """Vertical load per foot and fore/aft span of loaded floor contacts."""
    rear, front = np.inf, -np.inf
    result = np.zeros(3)
    force = np.zeros(6)
    for i, contact in enumerate(data.contact):
        if floor not in contact.geom:
            continue
        sign = 1 if contact.geom[0] == floor else -1
        body = model.geom_bodyid[contact.geom[1 if sign == 1 else 0]]
        mj.mj_contactForce(model, data, i, force)
        fz = sign * (contact.frame.reshape(3, 3).T @ force[:3])[2]
        result[feet.index(body) if body in feet else 2] += fz
        if fz > 1.e-6 and body in feet:
            x = (contact.pos[:2] - origin) @ forward
            rear, front = min(x, rear), max(x, front)
    mid = .5*(rear + front) if front >= rear else np.nan
    return result, mid, rear, front


def rollout(policy, name):
    seconds, commands = CASES[name]
    model = policy.preview.ik.model
    data = mj.MjData(model)
    pelvis = policy.preview.ik.pelvis
    feet = policy.preview.ik.feet
    soles = np.flatnonzero(np.isin(model.geom_bodyid, feet) & (model.geom_type == mj.mjtGeom.mjGEOM_CAPSULE))
    floor = model.geom('terrain').id
    names = ['robot/'+n for n in contract['joint_names']]
    joints = [model.joint(n).id for n in names]
    qa, va = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
    act = [model.actuator(n).id for n in names]
    q0 = np.asarray(contract['default_q'])
    zero = np.zeros_like(q0)
    assert model.opt.timestep == .005 and len(soles) == 14
    np.testing.assert_allclose(model.actuator_gainprm[act, 0], policy.kp)
    np.testing.assert_allclose(-model.actuator_biasprm[act, 2], policy.kd)
    data.qpos[:7] = [0, 0, 1, 1, 0, 0, 0]
    data.qpos[qa] = data.ctrl[act] = q0
    mj.mj_forward(model, data)
    height = (data.geom_xpos[soles, 2] - model.geom_size[soles, 0]
              - abs(data.geom_xmat[soles, 8])*model.geom_size[soles, 1])
    data.qpos[2] -= height.min()
    mj.mj_forward(model, data)
    suspension.RELEASE_SECONDS = 3.
    rope = suspension.Suspension(model, data)
    for shoulder, band in zip(rope.shoulders, rope.bands):
        pos = data.xpos[shoulder].copy()
        band.point = np.array([pos[0], pos[1], 3.])
        band.length = np.linalg.norm(band.point-pos) - .60*rope.weight/(2*band.stiffness)
    rope.active = True
    settled = 0
    for _ in range(40):
        rope.apply(True)
        mj.mj_step(model, data, nstep=2)
        mj.mj_forward(model, data)
        ok = max(abs(data.qpos[qa]-q0)) <= .10 and max(abs(data.qvel[va])) <= .20
        settled = settled+1 if ok else 0
    assert settled >= 20
    start = JointCommand(q0, zero, zero, policy.kp, policy.kd)
    cycle = SimpleNamespace(_handoff_origin=start, tick=0, zeros=zero)
    x0 = data.qpos[0]
    policy.enter(data.qpos[3:7].copy())
    torso = model.body('robot/waist_pitch_link').id
    knees = [model.joint('robot/knee_pitch_'+side+'_joint').qposadr[0] for side in 'lr']
    rows, stages, pose, margins = [], [], [], []
    gather_sides = []
    rolls, max_step = [], 0.
    prev_target = q0.copy()
    for k in range(seconds*100):
        if k % 2 == 0:
            cmd = next((cmd for begin, end, cmd in commands if begin*100 <= k < end*100), ZERO)
            state = JointState(data.qpos[qa].copy(), data.qvel[va].copy(), zero)
            goal = policy.step(state, data.qpos[3:7].copy(), data.qvel[3:6].copy(), cmd)
            target = JointCommand(goal, zero, zero, policy.kp, policy.kd)
            stage = policy.preview.phase(policy.frame-1)
        cycle.tick = k
        data.ctrl[act] = HardwareCycle._handoff_command(cycle, target).position
        max_step = max(max_step, float(np.abs(data.ctrl[act] - prev_target).max()))
        prev_target = data.ctrl[act].copy()
        rope.apply(False)
        if k >= 300:
            assert not np.any(data.xfrc_applied)
        mj.mj_step(model, data, nstep=2)
        mj.mj_forward(model, data)
        rotation = data.xmat[pelvis].reshape(3,3)
        yaw = np.arctan2(rotation[1,0], rotation[0,0])
        forward = np.array([np.cos(yaw), np.sin(yaw)])
        origin = data.xpos[feet,:2].mean(0)
        load, mid, rear, front = contacts(model, data, floor, feet, forward, origin)
        com = (data.subtree_com[pelvis,:2]-origin) @ forward
        # Fore/aft distances only. A transient loss of toe/heel contact
        # moves the support midpoint even if the COM itself barely changes.
        margins.append([1000*(com-rear), 1000*(front-com)])
        up = data.xmat[torso].reshape(3,3)[:,2]
        pitch = np.rad2deg(np.arctan2(up[:2] @ forward, up[2]))
        left_axis = np.array([-forward[1], forward[0]])
        rolls.append(float(np.rad2deg(np.arctan2(-up[:2] @ left_axis, up[2]))))
        pose.append([pitch, 1000*com, 1000*mid, *np.rad2deg(data.qpos[knees]), yaw])
        rows.append(np.r_[data.qpos[:3], data.xpos[feet,:2].ravel(), load, data.xmat[pelvis,8]])
        if stage.kind == 'gather' and (not stages or stages[-1] != 'gather'):
            gather_sides.append('L' if stage.side == 0 else 'R')
        stages.append(stage.kind)
        if load[2] > 5 or data.qpos[2] < .50 or not np.isfinite(rows[-1]).all():
            raise RuntimeError(f'{name} failed at {k/100}s')
    a, pose = np.asarray(rows), np.asarray(pose)
    pose[:,5] = np.unwrap(pose[:,5])

    def rest(begin, end):
        samples = a[begin:end]
        balance = pose[begin:end,:5]
        if not np.isfinite(balance).all():
            raise RuntimeError(f'{name} invalid posture or no ground contact in stationary window')
        angles = balance[:,0]
        pitch, com, mid, left, right = balance.mean(0)
        front_err = balance[:,1]-balance[:,2]
        asymmetry = np.abs(balance[:, 3] - balance[:, 4])
        edges = np.asarray(margins[begin:end])
        forces = samples[:,7:9]
        share = 100 * forces.sum(0) / forces.sum()
        span = 1000*np.ptp(samples[:,3:7],axis=0).max()
        stable = (all(s == 'stand' for s in stages[begin:end]) and
                  forces.min() > 5 and span < 3 and edges.min() > 0)
        # Static design targets apply to averages. Keep extrema to expose drift.
        target = (abs(pitch - 2.) <= .5 and abs(com-43) <= 2 and abs(com-mid) <= 2
                  and asymmetry.mean() <= .3 and asymmetry.max() <= .5
                  and max(abs(left-25),abs(right-25)) <= 1 and abs(share[0]-50) <= 2)
        return dict(window_s=[begin/100,end/100], torso_deg=round(float(pitch),4),
                    torso_roll_deg=round(float(np.mean(rolls[begin:end])),4),
                    peak_abs_torso_deg=round(float(max(abs(angles))),4),
                    com_mm=round(float(com),3), support_mid_mm=round(float(mid),3),
                    com_minus_mid_mm=round(float(com-mid),3),
                    min_rear_front_margin_mm=edges.min(0).round(3).tolist(),
                    com_range_mm=np.round([balance[:,1].min(), balance[:,1].max()],3).tolist(),
                    peak_abs_com_minus_mid_mm=round(float(max(abs(front_err))),3),
                    knees_deg=np.round([left,right],3).tolist(), load_pct=share.round(3).tolist(),
                    mean_abs_knee_gap_deg=round(float(asymmetry.mean()),4),
                    peak_abs_knee_gap_deg=round(float(asymmetry.max()),4),
                    min_foot_load_N=forces.min(0).round(2).tolist(),
                    foot_xy_range_max_mm=round(float(span),3),
                    stable=bool(stable), in_target=bool(target))

    early = rest(300, 600)
    initial = early if commands else rest(300, len(a))
    final = rest(len(a)-300 if commands else len(a)-500, len(a))
    if len(gather_sides) != len(commands):
        raise RuntimeError(f'{name} expected one gathering step per command')
    legs = []
    for begin, end, cmd in commands:
        start, window = round(begin*100)-1, round((end+3)*100)
        stop = rest(window, window+200)
        dx = a[window-1,:2]-a[start,:2]
        yaw = pose[start,5]
        local = np.array([[np.cos(yaw),np.sin(yaw)],[-np.sin(yaw),np.cos(yaw)]]) @ dx
        angle = pose[window-1,5]-yaw
        forward = angle*cmd[2] > 0 if cmd[2] else np.dot(cmd[:2],local) > 0
        legs.append(dict(command=cmd, gather_foot=gather_sides[len(legs)],
                         local_xy_mm=(1000*local).round(2).tolist(),
                         yaw_rad=round(float(angle),4), direction_ok=bool(forward), rest=stop))

    windows = [early,initial,final] + [leg['rest'] for leg in legs]
    ok = all(r['stable'] and r['in_target'] for r in windows) and all(leg['direction_ok'] for leg in legs)
    return dict(case=name, duration_s=seconds, early=early, initial=initial, final=final, legs=legs,
                max_serial_target_step_rad=round(max_step,5),
                min_height_m=round(float(a[:,2].min()),4),
                max_pelvis_tilt_deg=round(float(np.rad2deg(np.arccos(a[:,10].clip(-1,1))).max()),3),
                pelvis_dx_mm=round(float(1000*(a[-1,0]-x0)),3), pass_checks=ok)

if __name__ == '__main__':
    policy = WalkingPolicy()
    good = True
    for name in sys.argv[1:] or CASES:
        result = rollout(policy, name)
        print(json.dumps(result), flush=True)
        good &= result['pass_checks']
    sys.exit(0 if good else 1)
