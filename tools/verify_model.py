"""Validate the released Loong model and replay a frozen sequence of training-side targets."""
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from dex_mimic.deployment.runtime import Controller
from gait import bundle, contract


def verify_physics(m, c):
    if (mujoco.__version__, m.nu, m.opt.timestep, c['decimation']) != (c['mujoco_version'], 31, .005, 4):
        raise ValueError('Unexpected physics interface')
    for i, name in enumerate(c['joint_names']):
        j, a = m.joint('robot/' + name), m.actuator('robot/' + name)
        dof = int(j.dofadr[0])
        effort = c['effort_limits'][i]
        if int(a.trnid[0]) != j.id:
            raise ValueError(f'{name} actuator mapped to the wrong joint')
        np.testing.assert_allclose([a.gainprm[0], -a.biasprm[1], -a.biasprm[2], *a.forcerange],
                                   [c['kp'][i], c['kp'][i], c['kd'][i], -effort, effort], atol=1e-10, rtol=0)
        np.testing.assert_allclose([m.dof_armature[dof], m.dof_frictionloss[dof], m.dof_damping[dof]],
                                   [c['armature'][i], c['frictionloss'][i], c['viscous_damping'][i]], rtol=1e-6)
        np.testing.assert_allclose(j.range, [c['joint_pos_lower'][i], c['joint_pos_upper'][i]], atol=3e-7, rtol=0)
    for side in 'lr':
        body = m.body(f'robot/ankle_roll_{side}_link')
        capsules = np.flatnonzero((m.geom_bodyid == body.id) & (m.geom_type == mujoco.mjtGeom.mjGEOM_CAPSULE)
                                  & ((m.geom_contype | m.geom_conaffinity) != 0))
        if len(capsules) != 7:
            raise ValueError(f'{side} foot needs seven contact capsules')
        np.testing.assert_allclose(m.geom_solref[capsules], np.tile([.010, 1.], (7, 1)))
    np.testing.assert_array_equal(m.key('init_state').qpos[7:], c['default_q'])


def verify():
    c = contract
    for filename, key in [('policy.onnx', 'policy_sha256'), ('model.mjb', 'compiled_model_sha256')]:
        with (bundle / filename).open('rb') as stream:
            if hashlib.file_digest(stream, 'sha256').hexdigest() != c[key]:
                raise ValueError(f'{filename} differs from the export')
    m = mujoco.MjModel.from_binary_path(str(bundle / 'model.mjb'))
    verify_physics(m, c)
    fixture = Path(__file__).resolve().parents[1] / 'verification/gbtc_64.npz'
    ctl = Controller(bundle, fixture)
    inputs = {x.name: x.shape for x in ctl.session.get_inputs()}
    if inputs != {'obs_history': [1, 10, 105], 'goal': [1, 770]} or ctl.session.get_outputs()[0].shape != [1, 31]:
        raise ValueError('Unexpected ONNX signature')
    with np.load(fixture, allow_pickle=False) as z:
        actual = np.stack([ctl.step(q, v, quat, w) for q, v, quat, w in
                           zip(z['sensor_q'], z['sensor_qd'], z['sensor_quat'], z['sensor_gyro'], strict=True)])
        np.testing.assert_allclose(actual, z['expected_targets'], rtol=0, atol=2e-5)
        maximum = float(np.max(np.abs(actual - z['expected_targets'])))
    print(json.dumps(dict(iteration=c['iteration'], physical_joints=m.nu, foot_capsules=14,
                          frames=len(actual), max_abs_target_error_rad=maximum,
                          policy_sha256=c['policy_sha256']), indent=2))


if __name__ == '__main__':
    verify()
