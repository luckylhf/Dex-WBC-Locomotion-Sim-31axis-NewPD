"""Regression for the high-pelvis rightward landing in the native 100K viewer."""
import json
import unittest
from tempfile import TemporaryDirectory

import mujoco
import numpy as np

from gait import contract, dt
from realtime import carry_viewer
from realtime.hand_viewer import OMNI_OPTIONS
from realtime.omni_preview import OmniPreview
from realtime.sim import CALIBRATION


class LegIKTest(unittest.TestCase):
    def test_right_step_at_neutral_pelvis_height(self):
        calibration = json.loads(CALIBRATION.read_text())
        options = json.loads(OMNI_OPTIONS.read_text())
        planner = OmniPreview(calibration, options)
        # Recorded keyboard events (50 Hz). The second right landing at full
        # speed used to flip the hip by 155 degrees between frames 894 and 895.
        events = {38: -.05, 49: -.10, 116: -.15, 125: -.20, 782: -.25, 794: -.30, 1050: 0.}
        for frame in range(1200):
            if frame in events:
                planner.command(frame, (0., events[frame], 0.))
            planner.goal(frame)
        np.testing.assert_allclose(np.asarray(planner.positions)[:, 2],
                                   planner.ik.neutral_height, atol=1e-6, rtol=0)
        ref = np.asarray(planner.joints)
        right_hip = contract['joint_names'].index('hip_pitch_r_joint')
        self.assertLess(np.max(np.abs(np.diff(ref[:, right_hip]))), np.deg2rad(8.))
        self.assertTrue(np.all(np.abs(np.diff(ref, axis=0)) <= planner.ik.frame_step + 1e-6))
        # Verify the published references themselves by forward kinematics.
        model = planner.ik.model
        data = mujoco.MjData(model)
        for frame in range(885, 911):
            data.qpos[:3] = planner.positions[frame]
            data.qpos[3:7] = [1., 0., 0., 0.]
            data.qpos[planner.ik.qadr] = ref[frame]
            mujoco.mj_kinematics(model, data)
            error = np.linalg.norm(data.xpos[planner.ik.feet] - planner.feet[frame], axis=1)
            self.assertLess(float(max(error)), .0001, f'foot placement at {frame * dt:.2f}s')

    def test_default_heights_for_box_presets(self):
        for preset in ('empty', '1kg', 'transfer-10kg'):
            with self.subTest(preset=preset), TemporaryDirectory() as directory:
                args = carry_viewer.argument_parser().parse_args(
                    ['--headless', '--preset', preset, '--out', directory])
                session = carry_viewer.make_session(args)
                planner = session.preview
                for cmd in ((.1, 0., 0.), (.4, 0., 0.), (-.3, 0., 0.), (0., .3, 0.),
                            (0., -.3, 0.), (0., 0., .45), (0., 0., -.45)):
                    self.assertEqual(planner.recipe(cmd).crouch, 0.)
                planner.command(0, (.2, 0., 0.))
                planner.goal(130)
                planner.command(130, (0., 0., 0.))
                planner.goal(320)
                for block in planner.blocks:
                    self.assertAlmostEqual(block.height, planner.ik.neutral_height)
                np.testing.assert_allclose(np.asarray(planner.positions)[:, 2],
                                           planner.ik.neutral_height, atol=1e-6, rtol=0)
                self.assertEqual(planner.phase(320).kind, 'stand')

    def test_unreachable_ankle_target_then_recovery(self):
        planner = OmniPreview(json.loads(CALIBRATION.read_text()), json.loads(OMNI_OPTIONS.read_text()))
        ik = planner.ik
        frame = len(planner.positions) - 1
        feet = planner.feet[frame].copy()
        com, height = planner.com[frame], planner.height[frame]
        previous = ik.data.qpos[ik.qadr].copy()
        unreachable = feet.copy()
        unreachable[1, 1] -= 1.
        for target in [unreachable] + [feet] * 15:
            _, q = ik.solve(target, com, height)
            self.assertTrue(np.all(np.abs(q - previous) <= ik.frame_step + 1e-9))
            previous = q
        error = np.linalg.norm(ik.data.xpos[ik.feet] - feet, axis=1)
        self.assertLess(float(max(error)), .0001)
