"""Receding contact plan and continuous 50 Hz reference for Dex 31-axis."""
from dataclasses import dataclass, replace
from functools import lru_cache

import mujoco
import numpy as np

from command import recipe_for
from gait import bundle, contract, dt, smooth

LOOKAHEAD = contract['goal_frames']
STEP = 25
COM_FILTER_HALF_WINDOW = 125
ROT = np.eye(3, dtype=np.float32)
ROT6 = ROT[:, :2].reshape(-1)


@dataclass
class Block:
    start: int
    end: int
    kind: str
    side: int
    feet: np.ndarray
    cop: np.ndarray
    height: float
    path_xy: np.ndarray
    speed: float
    swing_end: float = 0.0
    lift: float = 0.0
    transfer: np.ndarray | None = None


IK_TOL = 2e-5
IK_STEP = .13  # radians per solver iteration
# dex_31.urdf leg velocity limits (rad/s), in hip-to-ankle order.
LEG_SPEED = {'hip_pitch': 16.75516, 'hip_roll': 16.75516, 'hip_yaw': 13.82301,
             'knee_pitch': 11.10029, 'ankle_pitch': 14.13717, 'ankle_roll': 14.13717}


class LegIK:
    def __init__(self, cfg, *, model=None):
        self.model = m = mujoco.MjModel.from_binary_path(str(bundle/'model.mjb')) if model is None else model
        self.data = d = mujoco.MjData(m)
        names = contract['joint_names']
        ids = [m.joint('robot/'+name).id for name in names]
        self.qadr = m.jnt_qposadr[ids]
        self.vadr = m.jnt_dofadr[ids]
        self.limits = m.jnt_range[ids] + [.005, -.005]
        self.legs = [np.array([names.index(f'{axis}_{side}_joint') for axis in LEG_SPEED])
                     for side in 'lr']
        self.frame_step = np.zeros(len(names))
        for leg in self.legs:
            self.frame_step[leg] = dt * np.array(list(LEG_SPEED.values()))
        self.has_reference = False
        self.feet = [m.body(f'robot/ankle_roll_{s}_link').id for s in 'lr']
        self.pelvis = m.body('robot/pelvis').id
        d.qpos[:7] = [0,0,.97,1,0,0,0]
        d.qpos[self.qadr] = contract['default_q']
        mujoco.mj_forward(m,d)
        self.neutral_feet = d.xpos[self.feet].copy()
        self.rot = d.xmat[self.feet].reshape(2,3,3).copy()
        cylinder = m.geom_type == mujoco.mjtGeom.mjGEOM_CYLINDER
        capsule = m.geom_type == mujoco.mjtGeom.mjGEOM_CAPSULE
        collidable = (m.geom_contype | m.geom_conaffinity) != 0
        for i, foot in enumerate(self.feet):
            geom = np.flatnonzero((m.geom_bodyid == foot) & collidable & (cylinder | capsule))
            a = d.geom_xmat[geom].reshape(-1,3,3)[:,2,2]
            r,h = m.geom_size[geom,:2].T
            radial_z = np.where(capsule[geom], r, r*np.sqrt(np.maximum(0,1-a*a)))
            floor = np.min(d.geom_xpos[geom,2]-radial_z-h*np.abs(a))
            self.neutral_feet[i,2] -= floor
        self.neutral_feet[:,1] -= np.sign(self.neutral_feet[:,1])*cfg.narrow
        self.neutral_height = .971 + (self.neutral_feet[:,2]-d.xpos[self.feet,2]).mean()
        self.jp = np.zeros((3,m.nv))
        self.jr = self.jp.copy()
        self.damping = np.eye(6)*.00012
        self.qp_workspace = np.empty((6, 6 + 7))  # mju_boxQP scratch for six joints
        self.max_error = 0.

    @staticmethod
    def pose_cost(offset, current, desired):
        return offset @ offset + .5 * np.sum((current - desired)**2)

    def fit_candidate(self, feet):
        """Fast candidate used to calibrate the released gaits; validated in solve()."""
        m, d = self.model, self.data
        for foot, rot, leg, target in zip(self.feet, self.rot, self.legs, feet):
            qa, va = self.qadr[leg], self.vadr[leg]
            for _ in range(12):
                mujoco.mj_kinematics(m, d)
                mujoco.mj_comPos(m, d)
                have = d.xmat[foot].reshape(3, 3)
                error = np.r_[target - d.xpos[foot], .5*np.cross(have.T, rot.T).sum(0)]
                if np.linalg.norm(error) < IK_TOL:
                    break
                mujoco.mj_jacBody(m, d, self.jp, self.jr, foot)
                jac = np.r_[self.jp[:, va], self.jr[:, va]]
                delta = jac.T @ np.linalg.solve(jac @ jac.T + self.damping, error)
                d.qpos[qa] = np.clip(d.qpos[qa] + np.clip(delta, -IK_STEP, IK_STEP),
                                     *self.limits[leg].T)

    def fit_leg(self, foot, rot, target, qa, va, lower, upper):
        m, d = self.model, self.data
        mujoco.mj_kinematics(m, d)
        for _ in range(12):
            have = d.xmat[foot].reshape(3, 3)
            offset = target - d.xpos[foot]
            cost = self.pose_cost(offset, have, rot)
            if cost < IK_TOL**2:
                return cost
            error = np.r_[offset, .5*np.cross(have.T, rot.T).sum(0)]
            mujoco.mj_comPos(m, d)
            mujoco.mj_jacBody(m, d, self.jp, self.jr, foot)
            jac = np.r_[self.jp[:, va], self.jr[:, va]]
            q = d.qpos[qa].copy()
            # Solve the bounded, damped least squares step jointly for hip, knee and ankle.
            step = np.zeros(6)
            rank = mujoco.mju_boxQP(step, self.qp_workspace, None,
                                    jac.T @ jac + self.damping, -jac.T @ error,
                                    np.maximum(lower - q, -IK_STEP), np.minimum(upper - q, IK_STEP))
            if rank < 0:
                return cost
            for scale in (1., .5, .25, .125):
                d.qpos[qa] = np.clip(q + scale * step, lower, upper)
                mujoco.mj_kinematics(m, d)
                trial = self.pose_cost(target - d.xpos[foot], d.xmat[foot].reshape(3, 3), rot)
                if trial < cost:
                    break
            else:
                d.qpos[qa] = q
                return cost
        return trial

    def fit_bounded(self, desired, limits):
        d = self.data
        for foot, rot, leg, target in zip(self.feet, self.rot, self.legs, desired):
            qa, va = self.qadr[leg], self.vadr[leg]
            lower, upper = limits[leg].T
            cost = self.fit_leg(foot, rot, target, qa, va, lower, upper)
            if cost > IK_TOL**2 and d.qpos[qa[3]] < IK_STEP:
                # Near full extension a local minimum can keep the knee on the
                # hyperextended branch. Try flexion within this frame's budget.
                best = d.qpos[qa].copy()
                seed = best.copy()
                seed[[0, 3, 4]] += IK_STEP * np.array([-.5, 1., -.5])
                d.qpos[qa] = np.clip(seed, lower, upper)
                if self.fit_leg(foot, rot, target, qa, va, lower, upper) >= cost:
                    d.qpos[qa] = best

    def feet_cost(self, feet):
        return max(self.pose_cost(target - self.data.xpos[foot],
                                  self.data.xmat[foot].reshape(3, 3), rot)
                   for foot, target, rot in zip(self.feet, feet, self.rot))

    def place_feet(self, feet, com, fit):
        m, d = self.model, self.data
        for _ in range(3):
            fit(feet)
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            d.qpos[:2] += .8 * (com - d.subtree_com[self.pelvis, :2])
        fit(feet)
        mujoco.mj_kinematics(m, d)

    def solve(self, feet, com, height):
        m, d = self.model, self.data
        d.qpos[2] = height
        start_pose = d.qpos.copy()
        previous = start_pose[self.qadr]
        self.place_feet(feet, com, self.fit_candidate)
        displacement = np.abs(d.qpos[self.qadr] - previous)
        too_fast = self.has_reference and np.any(displacement > self.frame_step)
        if too_fast or self.feet_cost(feet) > IK_TOL**2:
            # Discard the entire failed candidate, including its pelvis offset.
            # Share one motion budget across every iteration of this reference frame.
            limits = self.limits
            if self.has_reference:
                limits = np.column_stack((np.maximum(limits[:, 0], previous - self.frame_step),
                                          np.minimum(limits[:, 1], previous + self.frame_step)))
            d.qpos[:] = start_pose
            self.place_feet(feet, com, lambda targets: self.fit_bounded(targets, limits))
            cost = self.feet_cost(feet)
            if cost > IK_TOL**2 and self.has_reference:
                # When the request is infeasible, keep the better of the
                # bounded approximation and holding at the requested height/yaw.
                candidate = d.qpos.copy()
                d.qpos[:] = start_pose
                mujoco.mj_kinematics(m, d)
                if self.feet_cost(feet) > cost:
                    d.qpos[:] = candidate
                    mujoco.mj_kinematics(m, d)
        residual = np.linalg.norm(d.xpos[self.feet] - feet, axis=1).max()
        self.has_reference = True
        self.max_error = max(self.max_error, residual)
        return d.qpos[:3].copy(), d.qpos[self.qadr].copy()


class Preview:
    """Commit contact blocks near the policy lookahead, and extrapolate the last command."""

    def __init__(self, calibration, *, model=None):
        self.cfg = lru_cache(maxsize=128)(lambda speed: recipe_for(speed,calibration))
        nominal = replace(self.cfg(.1), **calibration.get("stand", {}))
        self.ik = LegIK(nominal, model=model)
        feet = self.ik.neutral_feet.copy()
        height = self.ik.neutral_height-nominal.crouch
        cop = self.center(feet,nominal)
        self.origin = Block(0,0,'stand',0,feet,cop,height,np.zeros(2),0.)
        self._com_filter_height = height
        self.blocks = [Block(0,250,'stand',0,feet,cop,height,np.zeros(2),0.)]
        self.speed = 0.
        self.positions = []
        self.joints = []
        self.revisions = []
        self.correction = None
        self.rebuild()
        self.fill(LOOKAHEAD+1)
        self.offset = self.positions[0].copy()
        self.offset[2] = 0.

    @staticmethod
    def center(feet,cfg):
        return feet.mean(0)[:2]+[cfg.x_cop,0.]

    @staticmethod
    def stance(feet,side,cfg):
        return feet[side,:2]+[cfg.x_cop,-np.sign(feet[side,1])*cfg.support_y]

    def add(self, kind, duration, side, feet, cop, height, xy, speed, swing=0., lift=0., **extras):
        start = self.blocks[-1].end if self.blocks else 0
        self.blocks.append(Block(start,start+duration,kind,side,feet,cop,height,xy,speed,
                                 swing,lift,**extras))

    def shift(self, previous, speed):
        cfg = self.cfg(speed)
        self.add('shift',round(cfg.first_hold/dt),0,previous.feet,
                 self.stance(previous.feet,1,cfg), self.ik.neutral_height-cfg.crouch,
                 previous.path_xy,speed)

    def step(self, previous, speed, scale, kind='walk'):
        cfg = self.cfg(speed)
        side = previous.side if previous.kind=='shift' else 1-previous.side
        dx = speed*STEP*dt*cfg.stride_scale*scale
        xy = previous.path_xy + [dx,cfg.heading_trim*dx]
        feet = previous.feet.copy()
        feet[side,:2] = self.ik.neutral_feet[side,:2]+xy
        stance = self.stance(previous.feet,1-side,cfg)
        self.add(kind,STEP,side,feet,self.stance(feet,side,cfg),
                 self.ik.neutral_height-cfg.crouch,xy,speed,STEP*dt-cfg.double,cfg.lift,
                 transfer=stance)

    def gather(self, previous):
        cfg = self.cfg(previous.speed)
        side = 1-previous.side
        feet = previous.feet.copy()
        initial = self.ik.neutral_feet
        trim = cfg.gather_trim_right if side else cfg.gather_trim
        feet[side,:2] = feet[1-side,:2]+initial[side,:2]-initial[1-side,:2]+[trim,0.]
        swing = STEP*dt-cfg.double
        self.add('gather',round((swing+cfg.gather)/dt),side,feet,self.center(feet,cfg),
                 previous.height,previous.path_xy,0.,swing,cfg.lift,
                 transfer=self.stance(previous.feet,1-side,cfg))

    def extend(self, through):
        while self.blocks[-1].end < through:
            b = self.blocks[-1]
            if b.kind in ('stand','gather'):
                if self.speed and b.kind=='stand':
                    self.shift(b,self.speed)
                else:
                    hold = 22 if self.speed else 200
                    self.add('stand',hold,b.side,b.feet,b.cop,b.height,b.path_xy,0.)
            else:
                n = 0
                for prior in reversed(self.blocks):
                    if prior.kind != 'walk':
                        break
                    n += 1
                ramp = (.8,.9)[n] if n < 2 else 1.
                self.step(b,self.speed,ramp)

    def command(self, frame, speed):
        if speed == self.speed:
            return
        earliest = frame+LOOKAHEAD+2
        splice = next(i for i,b in enumerate(self.blocks) if b.end>earliest)
        block = self.blocks[splice]
        stopping = self.blocks[splice-1].kind=='brake' if splice else False
        if block.kind in ('stand',) and not stopping:
            retained = Block(block.start,earliest,block.kind,block.side,block.feet,block.cop,
                             block.height,block.path_xy,block.speed)
            self.blocks = self.blocks[:splice]+[retained]
        else:
            self.blocks = self.blocks[:splice+1]
            stopping |= block.kind in ('brake','gather')
        self.speed = speed
        tail = self.blocks[-1]
        if stopping and tail.kind=='brake':
            self.gather(tail)
        elif not speed and tail.kind in ('shift','walk'):
            old_speed = tail.speed
            self.step(tail,old_speed,.80,'brake')
            self.step(self.blocks[-1],old_speed,.70,'brake')
            self.gather(self.blocks[-1])
        old_com = self.com
        self.extend(frame+260)
        self.rebuild()
        first = len(self.positions)
        # Old and new trajectories share committed footsteps. Fade the change in the
        # balance preview over 0.36 s to avoid a jump in root position or velocity.
        fade = min(19,len(old_com)-first)
        if fade>1:
            idx = slice(first,first+fade)
            mix = smooth(np.linspace(0.,1.,fade))[:,None]
            self.com[idx] = (1-mix)*old_com[idx]+mix*self.com[idx]
            self.correction = (first,self.com[idx].copy())
        self.revisions.append(dict(frame=frame,speed=speed,splice_frame=tail.end))

    def rebuild(self):
        length = self.blocks[-1].end
        self.feet = np.empty((length,2,3))
        self.cop = np.empty((length,2))
        self.height = np.empty(length)
        previous = self.origin
        for b in self.blocks:
            t = np.arange(b.end-b.start)*dt
            if not len(t):
                continue
            ix = slice(b.start,b.end)
            whole = smooth(t/((b.end-b.start)*dt))
            self.height[ix] = previous.height + whole*(b.height-previous.height)
            if b.swing_end:
                u = np.clip(t/b.swing_end,0.,1.)
                h = smooth(u)
                self.feet[ix] = previous.feet + h[:,None,None]*(b.feet-previous.feet)
                self.feet[ix,b.side,2] += b.lift*(4*u*(1-u))**3
                remain = (b.end-b.start)*dt-b.swing_end
                mix = smooth(np.clip((t-b.swing_end)/remain,0.,1.))
                self.cop[ix] = (previous.cop+h[:,None]*(b.transfer-previous.cop)
                                + mix[:,None]*(b.cop-b.transfer))
            else:
                self.feet[ix] = b.feet
                self.cop[ix] = previous.cop + whole[:,None]*(b.cop-previous.cop)
            previous = b
        window = COM_FILTER_HALF_WINDOW
        tim = np.arange(-window,window+1)*dt
        omega = np.sqrt(9.81/max(.6,self._com_filter_height-.14))
        weights = np.exp(-omega*np.abs(tim))
        weights /= weights.sum()
        self.com = np.stack([np.convolve(np.pad(x,window,mode='edge'),weights,mode='valid')
                             for x in self.cop.T],axis=1)
        if self.correction is not None:
            first,value = self.correction
            self.com[first:first+len(value)] = value

    def fill(self, through):
        if through+126 >= self.blocks[-1].end:
            self.extend(through+206)
            self.rebuild()
        for idx in range(len(self.positions),through+1):
            p,q = self.ik.solve(self.feet[idx],self.com[idx],self.height[idx])
            self.positions.append(p.astype(np.float32))
            self.joints.append(q.astype(np.float32))

    def phase(self,frame):
        return next(b for b in self.blocks if b.start<=frame<b.end)

    def goal(self, frame):
        end = frame+LOOKAHEAD+1
        self.fill(end)
        p = np.asarray(self.positions[frame:end+1],dtype=np.float32)-self.offset
        q = np.asarray(self.joints[frame:end+1],dtype=np.float32)
        velocity = np.diff(p,n=1,axis=0)
        v = (velocity[1:]+velocity[:-1])*(.5/dt)
        dq = (q[2:]-q[:-2])*(.5/dt)
        k = LOOKAHEAD
        features = np.concatenate((p[1:-1]-p[0],np.broadcast_to(ROT6,(k,6)),v,np.zeros_like(v),
                                   q[1:-1],.1*dq),axis=1)
        return features.reshape(-1)
