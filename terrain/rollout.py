"""A terrain episode uses actual MuJoCo sole loads, unassisted dynamics and ONNX feedback."""
import json

import mujoco as mj
import numpy as np

from dex_mimic.deployment.native_mujoco import Plant
from dex_mimic.deployment.runtime import Controller, quat_to_mat
from gait import bundle, contract, dt

# Leg-symmetric linear residual actor. Zero weights give the original 31-axis ONNX output.
JOINTS = ('hip_pitch','knee_pitch','ankle_pitch','hip_roll','ankle_roll')
FEATURES = ('one','pitch','pitch_rate','roll_mirrored','roll_rate_mirrored',
            'forward_error','side_error_mirrored','height_error','swing','foot_height_delta')
SHAPE = (len(JOINTS), len(FEATURES))
ACTION_LIMIT = .15


class Episode:
    def __init__(self, model, ref, path, *, policy_bundle=bundle):
        self.model, self.ref = model, ref
        ref.save_reference(path)
        self.controller = Controller(policy_bundle, path)
        self.floor = model.geom('terrain').id
        self.foot = {}
        for side, tag in enumerate('lr'):
            body = model.body(f'robot/ankle_roll_{tag}_link').id
            self.foot.update({int(i): side for i in np.flatnonzero(model.geom_bodyid==body)})
        self.obstacles = {i:model.geom(i).name for i in range(model.ngeom)
                          if model.geom(i).name.startswith(('rough_tile_', 'plum_pile_', 'stairs_', 'ramp_'))}
        self.static = set(self.obstacles) | {self.floor}
        self.idx = [[contract['joint_names'].index(f'{j}_{tag}_joint') for j in JOINTS] for tag in 'lr']
        self.required = set(ref.required)
        self.force = np.empty(6)
        self.weight = mj.mj_getTotalmass(model)*abs(model.opt.gravity[2])

    def contacts(self, data):
        supported = [{},{}]
        error = None
        for i,c in enumerate(data.contact):
            a,b = int(c.geom1),int(c.geom2)
            if b in self.static:
                a,b = b,a
                up = -c.frame[2]
            else:
                up = c.frame[2]
            if a not in self.static or c.dist > .001:
                continue
            if b not in self.foot:
                if c.dist < 0:
                    error = 'nonfoot_contact'
                continue
            if up < .6:
                continue
            mj.mj_contactForce(self.model, data, i, self.force)
            if self.force[0]*up < .015*self.weight:
                continue
            if a == self.floor:
                if self.ref.entry+.06 < c.pos[0] < self.ref.exit-.06:
                    error = 'floor_between_footholds'
                name = 'floor'
            else:
                name = self.obstacles[a]
                if name not in self.required:
                    error = 'wrong_foothold'
            foot = supported[self.foot[b]]
            foot[name] = max(foot.get(name,-np.inf),float(c.pos[0]))
        return supported, error

    def run(self, weights, seed, save=None, *, on_frame=None, on_substep=None, adjust_action=None, contact_clock=None):
        model, ref, ctl = self.model, self.ref, self.controller
        ctl.reset()
        p = Plant(ctl, scene_model=model)
        d = p.data
        rng = np.random.default_rng(seed)
        if seed:
            d.qpos[:2] += rng.uniform(-.012,.012,2)
            d.qvel[:2] += rng.uniform(-.015,.015,2)
        mj.mj_forward(model,d)
        self.reference_frame = 0
        if on_frame is not None:
            on_frame(d)
        visited = []
        gates = 0
        last_contacts = [set(),set()]
        reason = 'timeout'
        poses = [d.qpos.copy()] if save else []
        reference_frames = [0]
        stop_xy = []
        terminal_surface = getattr(ref, 'terminal_surface', None)
        tilt_max = 0.
        pos_err = []
        wait = 0
        while self.reference_frame < ref.frames-1:
            frame = self.reference_frame
            q, qd, quat, w = p.sensors()
            R = quat_to_mat(quat)
            err = ref.p[frame] - d.qpos[:3]
            phase = ref.phase(frame)
            if wait:
                original_goal = ctl.reference['goal'][frame].copy()
                ctl.reference['goal'][frame] = contact_clock.hold_goal(frame)
                try:
                    action = ctl.step(q,qd,quat,w)
                finally:
                    ctl.reference['goal'][frame] = original_goal
            else:
                action = ctl.step(q,qd,quat,w)
            for side, sign in enumerate((1,-1)):
                obs = np.clip([1., -R[2,0]*3, w[1]*.3, sign*R[2,1]*3, sign*w[0]*.3,
                               err[0]*4, sign*err[1]*5, err[2]*5,
                               float(phase.kind=='walk' and phase.side==side),
                               (ref.feet[frame,side,2]-ref.feet[frame,1-side,2])*4], -2.,2.)
                corr = ACTION_LIMIT*np.tanh(weights @ obs)
                corr[3:] *= sign
                action[self.idx[side]] += corr
            if adjust_action is not None:
                adjust_action(frame, phase, d, action)
            # A terrain residual is in radians, after ONNX target limiting.
            # Keep the residual within the same physical joint target limits.
            d.ctrl[p.aids] = np.clip(action, *ctl.joint_pos_limits)
            failure = None
            for _ in range(contract['decimation']):
                mj.mj_step(model,d)
                if on_substep is not None:
                    on_substep(phase, d)
                contacts, discrepancy = self.contacts(d)
                if discrepancy:
                    failure = discrepancy
                for name in ref.required[len(visited):]:
                    if any(name in foot for foot in contacts):
                        visited.append(name)
                    else:
                        break
                for name, center_x in ref.checkpoints[gates:]:
                    if any(name in foot and (center_x is None or abs(foot[name]-center_x)<=.22) for foot in contacts):
                        gates += 1
                    else:
                        break
                last_contacts = contacts
                if failure:
                    break
            mj.mj_forward(model,d)
            wait_reason = contact_clock.wait_reason(frame, d) if contact_clock is not None and not failure else None
            if wait_reason is not None:
                wait += 1
                ctl.frame = frame
                if wait > contact_clock.max_wait:
                    failure = wait_reason + '_timeout'
            else:
                wait = 0
                self.reference_frame = frame+1 if contact_clock is None or failure else contact_clock.next_frame(frame)
                if contact_clock is not None:
                    ctl.frame = self.reference_frame
            if on_frame is not None:
                on_frame(d)
            if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
                raise FloatingPointError('Nonfinite physical state')
            if save:
                poses.append(d.qpos.copy())
                reference_frames.append(self.reference_frame)
            tilt = np.degrees(np.arccos(np.clip(quat_to_mat(d.qpos[3:7])[2,2],-1,1)))
            tilt_max = max(tilt_max,tilt)
            pos_err.append(np.linalg.norm(err))
            if failure or tilt > 50 or abs(err[1])>.48 or abs(err[0])>.85:
                reason = failure or ('tilt' if tilt>50 else 'off_route')
                break
            if frame >= ref.frames-31 or terminal_surface is not None:
                stop_xy.append(d.qpos[:2].copy())
            if contact_clock is not None and contact_clock.finished:
                break
        finish = ref.finish if terminal_surface is None else ref.terminal_x
        progress = float(np.clip((d.qpos[0]-ref.p[0,0])/(finish-ref.start),0.,1.))
        drift = float(np.linalg.norm(np.ptp(stop_xy[-30:],axis=0))) if len(stop_xy)>=30 else None
        if terminal_surface is None:
            arrived = (min(d.xpos[model.body(f'robot/ankle_roll_{s}_link').id,0] for s in 'lr')>ref.exit+.06
                       and all('floor' in foot for foot in last_contacts) and abs(d.qpos[1]-ref.lane_y)<.27)
        else:
            support = getattr(ref, 'terminal_support', None) or (terminal_surface, terminal_surface)
            arrived = (contact_clock is not None and contact_clock.finished and
                       all(name in foot for name, foot in zip(support, last_contacts, strict=True))
                       and abs(d.qpos[1]-ref.lane_y)<.27)
        passed = bool(reason=='timeout' and gates==len(ref.checkpoints) and arrived and drift is not None and drift<.04)
        elapsed_for_score = d.time if contact_clock is None else self.reference_frame*dt
        score = (3*gates/len(ref.checkpoints) + 2*progress + .6*elapsed_for_score/((ref.frames-1)*dt)
                 - min(1.,np.mean(pos_err)) + 2*passed)
        report = dict(course=ref.course, part=ref.part, seed=seed, passed=passed,
                      end=('completed' if passed else 'missed_gate') if reason=='timeout' else reason,
                      score=float(score), support_sequence=visited, required=ref.required, progress=progress,
                      loaded_checkpoints=gates, total_checkpoints=len(ref.checkpoints),
                      elapsed_s=round(d.time,4), root_xyz=d.qpos[:3].tolist(), max_tilt_deg=float(tilt_max),
                      exit_both_feet=bool(arrived), final_0_6s_drift_m=drift,
                      max_reference_ik_error_m=float(ref.ik.max_error))
        if terminal_surface is not None:
            report['terminal_surface'] = terminal_surface
        if save:
            save.mkdir(parents=True,exist_ok=True)
            (save/'metrics.json').write_text(json.dumps(report,indent=2)+'\n')
            frames = np.asarray(reference_frames)
            np.savez_compressed(save/'rollout.trajectory.npz', qpos=poses, reference_root=ref.p[frames],
                                reference_joints=ref.q[frames], reference_frame=frames,
                                control_dt=dt, final_physics_s=d.time,
                                terrain_course=ref.course,
                                policy_sha256=ctl.contract['policy_sha256'])
        return report
