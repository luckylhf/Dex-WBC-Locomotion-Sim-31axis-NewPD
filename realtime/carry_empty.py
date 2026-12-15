"""Wrist load estimation, two-hand holding targets and box contact measurements."""
from collections import deque
import json

import mujoco
import numpy as np

from dex_mimic.deployment.runtime import Controller
from gait import bundle, contract
from .carry_model import ARM_ORDER, SIDES
from .omni import FootMeasurements
from .preview import ROT, STEP


class WristSensors:
    def __init__(self,m):
        self.ids=np.array([m.site(f'carry/wrench_{s}').id for s in SIDES])
        self.bodies=m.site_bodyid[self.ids]
        self.distal_mass=m.body_subtreemass[self.bodies].copy()
        self.addr=np.array([[m.sensor_adr[m.sensor(f'carry/{k}_{s}').id] for k in ('force','torque')] for s in SIDES])
        self.gravity=m.opt.gravity.copy()
        self.g=abs(self.gravity[2])

    def read(self,d):
        local=np.asarray([[d.sensordata[adr:adr+3].copy() for adr in arm] for arm in self.addr])
        axes=d.site_xmat[self.ids].reshape(2,3,3)
        world=np.einsum('sij,skj->ski',axes,local)
        hand_weight=self.distal_mass[:,None]*(-self.gravity)
        lever=d.subtree_com[self.bodies]-d.site_xpos[self.ids]
        correction=np.stack([hand_weight,np.cross(lever,hand_weight)],axis=1)
        return local,world-correction


class LoadEstimate:
    def __init__(self,g):
        self.g=g
        self.window=deque(maxlen=4*STEP)
        self.feedforward=0.
        self.stage=None

    def update(self,force,stage,grip_ok,box_contact):
        vertical=force[:,2].copy()
        instantaneous=float(vertical.sum()/self.g)
        stable=stage in ('stand','walk') and grip_ok and not box_contact
        if stage!=self.stage or not stable:
            self.window.clear()
        self.stage=stage
        if stable:
            self.window.append(vertical)
        n=4*STEP if stage=='walk' else 2*STEP
        if len(self.window)<n:
            return instantaneous,None,False
        samples=np.array(self.window)[-n:]
        half_steps=samples.reshape(-1,STEP,2).mean(1)
        kg=half_steps.sum(1)/self.g
        valid=bool(np.std(kg)<.08 and np.min(half_steps.mean(0))>0.)
        mass=float(kg.mean()) if valid else None
        if valid:
            goal=max(0.,mass)
            self.feedforward+=.04*(goal-self.feedforward)
        return instantaneous,mass,valid



# Rounded wrist estimate from the verified empty-box stand, used only as tare.
EMPTY_TARE_KG = .650
LOAD_BINS = np.arange(11)


def mass_bin(estimate):
    """0 is the empty box; -1 defers classification until a valid window."""
    return -1 if estimate is None else int(np.argmin(np.abs(LOAD_BINS-(estimate-EMPTY_TARE_KG))))


class Holding:
    def __init__(self,plant,arms,gravity_gain,payload_gain):
        self.m,self.d=plant.model,plant.data
        self.arm=arms
        self.qa,self.va=plant.qadr[ARM_ORDER],plant.vadr[ARM_ORDER]
        self.kp=self.m.actuator_gainprm[plant.aids[ARM_ORDER],0].copy()
        self.bias=np.zeros(self.m.nv)
        self.jac=np.zeros((3,self.m.nv))
        self.data=mujoco.MjData(self.m)
        self.grip=[self.m.site(f'carry/hand_{s}').id for s in SIDES]
        self.gravity_gain=gravity_gain
        self.payload_gain=payload_gain

    def targets(self,mass):
        self.data.qpos[:]=self.d.qpos
        mujoco.mj_fwdPosition(self.m,self.data)
        mujoco.mj_rne(self.m,self.data,0,self.bias)
        torque=self.gravity_gain*self.bias[self.va].copy()
        support = np.empty_like(torque)
        for i,site in enumerate(self.grip):
            mujoco.mj_jacSite(self.m,self.data,self.jac,None,site)
            support[i]=self.payload_gain*self.jac[2,self.va[i]]*.5*abs(self.m.opt.gravity[2])*mass
        corrected=np.clip((torque+support)/self.kp,-.12,.12)
        effect=corrected-np.clip(torque/self.kp,-.12,.12)
        return self.arm+corrected,effect


class CarryMeasurements(FootMeasurements):
    def __init__(self,plant):
        super().__init__(plant)
        m=plant.model
        self.box=plant.box_id
        self.box_contact_steps=0
        self.box_ground_steps=0
        self.hand_sites=np.array([m.site(f'carry/hand_{s}').id for s in SIDES])
        self.box_sites=np.array([m.site(f'carry/box_{s}').id for s in SIDES])
        self.grips=np.array([m.equality(f'carry/grip_{s}').id for s in SIDES])
        self.eq_wrench=np.zeros(m.nv)
        self.grip_overlimit_steps=0

    def contact_box(self):
        m,d=self.plant.model,self.plant.data
        other=[]
        for c in d.contact:
            if c.dist>=0:
                continue
            a,b=int(c.geom1),int(c.geom2)
            if m.geom_bodyid[a]==self.box:
                other.append(b)
            elif m.geom_bodyid[b]==self.box:
                other.append(a)
        return bool(other),any(g in self.ground for g in other)

    def grip_errors(self):
        d=self.plant.data
        delta=d.site_xpos[self.hand_sites]-d.site_xpos[self.box_sites]
        R,H=[d.site_xmat[sites].reshape(2,3,3) for sites in (self.hand_sites,self.box_sites)]
        angle=np.arccos(np.clip((np.einsum('sij,sij->s',R,H)-1)*.5,-1.,1.))
        return np.linalg.norm(delta,axis=1),angle

    def support(self):
        p=self.plant
        forces=[]
        for eq in self.grips:
            same=(p.data.efc_type==mujoco.mjtConstraint.mjCNSTR_EQUALITY)&(p.data.efc_id==eq)
            selection=np.where(same,p.data.efc_force,0.)
            mujoco.mj_mulJacTVec(p.model,p.data,self.eq_wrench,selection)
            forces.append(self.eq_wrench[p.bv:p.bv+6].copy())
        return np.asarray(forces)

    def step(self,target,fixture=None):
        p,m,d=self.plant,self.plant.model,self.plant.data
        d.ctrl[p.aids]=target
        for _ in range(contract['decimation']):
            if fixture is not None:
                fixture.apply()
            mujoco.mj_step(m,d)
            _,rub,body=self.contacts()
            contact,ground=self.contact_box()
            self.rub_steps+=rub
            self.body_steps+=body
            self.box_contact_steps+=contact
            self.box_ground_steps+=ground
        mujoco.mj_forward(m,d)
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError('Non-finite box rollout')
        if np.max(self.grip_errors()[0])>.02:
            self.grip_overlimit_steps+=1


def controller_for(preview,out,ticks):
    meta={key:contract[key] for key in ('feature_contract','model_sha256','joint_names','goal_frames','control_dt','tracked_bodies')}
    meta['num_frames']=2
    path=out/'initial_reference.npz'
    p0,q0=preview.positions[0]-preview.offset,preview.joints[0]
    np.savez_compressed(path,metadata=json.dumps(meta),root_p=np.tile(p0,(2,1)),
                        root_R=np.repeat(ROT[None],2,axis=0),q=np.tile(q0,(2,1)),
                        goal=np.tile(preview.goal(0),(2,1)))
    ctl=Controller(bundle,path)
    ctl.frames=ticks+1
    ctl.reference['goal']=np.zeros((ticks+1,contract['goal_dim']),dtype=np.float32)
    ctl.reference['root_R']=np.broadcast_to(ROT,(ticks+1,3,3))
    return ctl
