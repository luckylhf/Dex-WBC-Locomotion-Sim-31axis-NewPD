"""Foot placements and 50 Hz BlinkMimic goals from the shipped MuJoCo collision surfaces."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from command import recipe_for
from gait import bundle, contract, dt, smooth
from realtime.preview import Block, LegIK, LOOKAHEAD, Preview, ROT, ROT6
from realtime.sim import CALIBRATION
from tools.box_scene import compile_scene, scene

XML = Path(__file__).with_name('scene_terrain.xml')
SCENES = {
    'rough-tiles': ('rough-tiles',),
    'piles': ('piles',),
    'stairs': ('stairs-low','stairs-mid','stairs-high'),
    'ramps': ('ramp-10','ramp-20','ramp-30'),
}
FAMILY = {course: family for family, courses in SCENES.items() for course in courses}
COURSES = tuple(FAMILY)
SOLE_X = .045  # midpoint of the 31-axis foot capsule footprint, ahead of the ankle


def scene_file(family):
    if family not in SCENES:
        raise ValueError(f'Unknown terrain scene: {family}')
    return XML.parent/'scenes'/f'{family}.xml'


def terrain_digest():
    # The identity is over the actual geometry, independent of the split into four XML files.
    root = ET.Element('mujoco',model='xSIM terrain courses')
    body = ET.SubElement(root,'worldbody')
    for family in SCENES:
        body.extend(ET.parse(scene_file(family)).findall('worldbody/geom'))
    ET.indent(root)
    return hashlib.sha256(ET.tostring(root,encoding='utf-8')+b'\n').hexdigest()


def world(family=None):
    xml = XML if family is None else scene_file(family)
    original = mj.MjModel.from_binary_path(str(bundle / 'model.mjb'))
    spec = scene(contract)
    spec.attach(mj.MjSpec.from_file(str(xml)), prefix='', frame=spec.worldbody.add_frame())
    return compile_scene(original, spec)


@dataclass(frozen=True)
class Surface:
    name: str
    x: float
    y: float
    z: float
    half: float
    slope: float
    cross_slope: float = 0.

    def height(self, x):
        return self.z + (x - self.x) * self.slope


def surfaces(model, course, row):
    prefix = f'plum_pile_{row}_' if course == 'piles' else course.replace('-', '_') + '_'
    if course == 'rough-tiles':
        prefix = (f'rough_tile_{row}_', f'rough_tile_{row+1}_')
    result = []
    for i in range(model.ngeom):
        g = model.geom(i)
        if not g.name.startswith(prefix):
            continue
        x, y, z = g.pos
        if g.type[0] == mj.mjtGeom.mjGEOM_CYLINDER:
            result.append(Surface(g.name, x, y, z + g.size[1], g.size[0], 0.))
        else:
            rot = np.empty(9)
            mj.mju_quat2Mat(rot, g.quat)
            R = rot.reshape(3, 3)
            top = g.pos + g.size[2] * R[:, 2]
            width = np.abs(R[0,:2]) @ g.size[:2]
            result.append(Surface(g.name, top[0], top[1], top[2], width,
                                  -R[0,2]/R[2,2], -R[1,2]/R[2,2]))
    if course == 'rough-tiles':
        return sorted(result, key=lambda g: (int(g.name.split('_')[-1]), -g.y))
    return sorted(result, key=lambda g: g.x)


def surface_rotation(slopes):
    x, y = slopes
    normal = np.array([-x, -y, 1.])
    forward = np.array([1., 0., x])
    normal /= np.linalg.norm(normal)
    forward /= np.linalg.norm(forward)
    return np.column_stack((forward, np.cross(normal, forward), normal))


class CourseReference(Preview):
    """Preplan a single continuous crossing, including approach and exit to level ground."""

    def __init__(self, model, course, part='full', row=2):
        self.course, self.part = course, part
        all_surfaces = surfaces(model, course, row)
        if not all_surfaces:
            raise ValueError(f'Empty terrain lane: {course} row {row}')
        self.lane_y = np.mean([g.y for g in all_surfaces])
        self.entry = min(g.x-g.half for g in all_surfaces)
        self.exit = max(g.x+g.half for g in all_surfaces)
        self.cfg_walk = cfg = recipe_for(.3, json.loads(CALIBRATION.read_text()))
        self.ik = LegIK(cfg, model=model)
        self.flat_rotation = self.ik.rot.copy()
        self.neutral = self.ik.neutral_feet.copy()
        # Keep reach in the trailing leg as the pelvis rises above the lower foothold.
        self.base_height = self.ik.neutral_height - (.22 if course in ('piles','stairs-high') else .12)
        start = self.entry - .31
        lane = all_surfaces
        if part == 'down':
            if course == 'rough-tiles':
                raise ValueError('Use a full crossing for rough tiles')
            peak = (1 if course.startswith('ramp') else int(np.argmax([g.z for g in lane])))
            lane = lane[peak:]
            start = lane[0].x if not course.startswith('ramp') else lane[0].x - lane[0].half + .17
        self.required = [g.name for g in lane]
        # Loaded contacts must progress along each 3 m ramp. Touching only the
        # foot or the crest would otherwise count as traversing that panel.
        self.checkpoints = ([(g.name, g.x + fraction*g.half) for g in lane
                             for fraction in (-.75,0.,.75)] if course.startswith('ramp')
                            else [(g.name, None) for g in lane])
        self.start = start
        self.finish = self.exit + .32
        initial = lane[0] if part == 'down' else None
        self.world_offset = np.array([start, self.lane_y, 0.])
        feet = self.neutral.copy()
        # A sole-center coordinate is used for selecting terrain targets; IK takes an ankle.
        feet[:, 0] = -SOLE_X
        if course == 'piles':
            feet[:, 1] = [.092, -.092]
        z0 = 0. if initial is None else initial.height(start)
        slope0 = 0. if initial is None else initial.slope
        feet[:, 2] += z0 - SOLE_X*slope0
        self._com_filter_height = self.base_height
        self.correction = None
        self.origin = Block(0, 0, 'stand', 1, feet, self.center(feet, cfg),
                            self.base_height+z0, np.zeros(2), 0.)
        self.blocks = []
        self.angles = []
        self.last_slopes = np.array([[slope0, 0.], [slope0, 0.]])
        self.next_side = 0
        self.append_hold('stand', 50, self.origin, self.origin.cop)
        self.append_hold('shift', 32, self.blocks[-1], self.stance(feet, 1, cfg))
        if initial is None:
            for x in (self.entry-.16, self.entry-.15):
                self.land(x, None)
        if course == 'rough-tiles':
            for g in lane:
                self.land(g.x, g)
        elif course.startswith('stairs'):
            for g in lane[int(part == 'down'):]:
                self.land(g.x, g)
                self.land(g.x, g)
        elif course.startswith('ramp'):
            for g in lane:
                left = max(start, g.x - g.half)
                right = g.x + g.half
                for x in np.linspace(left, right, max(2, int(np.ceil((right-left)/.17))+1))[1:]:
                    self.land(x-.035, g)
        else:
            # Two successive footprints on each 50 cm diameter pile give takeoff close to its rim.
            for g in lane:
                for x in (g.x-.085, g.x-.075, g.x+.085, g.x+.09):
                    if x > start+.01:
                        self.land(x, g)
        for x in (self.exit+.17, self.finish, self.finish):
            self.land(x, None)
        b = self.blocks[-1]
        self.append_hold('stand', 100, b, self.center(b.feet,cfg))
        self.rebuild()
        if course == 'piles':
            # At the largest gap the trailing foot remains high while the leading leg
            # reaches down. Reserve knee flexion throughout this split stance.
            reach = np.sqrt(np.maximum(.1,.855**2-(self.feet[:,:,0]-self.com[:,0,None])**2))
            self.height = np.minimum(self.height,(self.feet[:,:,2]+reach).min(axis=1))
        self.frames = self.blocks[-1].end
        self.p, self.q = [], []
        for feet, xy, height, slopes in zip(self.feet, self.com, self.height, self.angles):
            self.ik.rot = np.stack([surface_rotation(a) @ rot for a, rot in zip(slopes,self.flat_rotation)])
            p, q = self.ik.solve(feet, xy, height)
            self.p.append(p + self.world_offset)
            self.q.append(q)
        self.p = np.asarray(self.p, dtype=np.float32)
        self.q = np.asarray(self.q, dtype=np.float32)
        self.goal = self.make_goals()

    def append_hold(self, kind, length, prev, cop):
        self.add(kind, length, prev.side, prev.feet.copy(), cop, prev.height, prev.path_xy, 0.)
        self.angles.extend([self.last_slopes.copy()]*length)

    def land(self, x, surface):
        cfg = self.cfg_walk
        b = self.blocks[-1]
        side = self.next_side
        self.next_side = 1-side
        feet = b.feet.copy()
        slope = surface.slope if surface else 0.
        z = surface.height(x) if surface else 0.
        feet[side,0] = x-self.start-SOLE_X
        if self.course == 'rough-tiles':
            feet[side,1] = surface.y-self.lane_y if surface else self.neutral[side,1]
        feet[side,2] = self.neutral[side,2] + z-SOLE_X*slope
        rise = feet[side,2] - b.feet[side,2]
        length = 32 if self.course.startswith('stairs') else 38 if self.course=='piles' else 25
        swing = length*dt-.14
        lift = .065 + .55*abs(rise)
        height = self.base_height + np.mean(feet[:,2]-self.neutral[:,2])
        self.add('walk',length,side,feet,self.stance(feet,side,cfg),height,
                 feet[:,:2].mean(0),.3,swing,lift,transfer=self.stance(b.feet,1-side,cfg))
        u = smooth(np.clip(np.arange(length)*dt/swing, 0., 1.))
        target = np.array([slope, surface.cross_slope if surface else 0.])
        angles = np.tile(self.last_slopes, (length,1,1))
        angles[:,side] += u[:,None]*(target-self.last_slopes[side])
        self.angles.extend(angles)
        self.last_slopes[side] = target

    def make_goals(self):
        # Match Preview.goal's centered velocities and relative future translations, including at rest.
        p = np.pad(self.p, ((0, LOOKAHEAD+1),(0,0)), mode='edge')
        q = np.pad(self.q, ((0, LOOKAHEAD+1),(0,0)), mode='edge')
        i = np.arange(self.frames)[:,None] + np.arange(1,LOOKAHEAD+1)
        shape = (self.frames, LOOKAHEAD)
        features = (p[i]-self.p[:,None], np.broadcast_to(ROT6, (*shape,6)),
                    (p[i+1]-p[i-1])/(2*dt), np.zeros((*shape,3),dtype=np.float32),
                    q[i], .1*(q[i+1]-q[i-1])/(2*dt))
        return np.concatenate(features,axis=-1).reshape(self.frames,-1).astype(np.float32)

    def save_reference(self, path):
        meta = {k:contract[k] for k in ('feature_contract','model_sha256','joint_names',
                                       'goal_frames','control_dt','tracked_bodies')}
        meta['num_frames'] = self.frames
        # These fields supply the initial plant state and every subsequent ONNX inference.
        np.savez_compressed(path, metadata=json.dumps(meta), q=self.q, root_p=self.p,
                            root_R=np.broadcast_to(ROT,(self.frames,3,3)), goal=self.goal,
                            root_v=np.gradient(self.p,dt,axis=0), qd=np.gradient(self.q,dt,axis=0),
                            root_w=np.zeros_like(self.p))
