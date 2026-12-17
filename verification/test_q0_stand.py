"""Offline checks for the unloaded standing reference and its walking transitions."""
import hashlib
import json
import unittest
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

from gait import contract, dt
from realtime.sim import CALIBRATION
from realtime.omni_preview import OmniPreview, ZERO, yaw_rot


class StandingReference(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        options = json.loads((Path(__file__).resolve().parents[1] / 'realtime/omni_calibration.json').read_text())
        cls.policy = SimpleNamespace(calibration=json.loads(CALIBRATION.read_text()), options=options)
        ik = OmniPreview(cls.policy.calibration, options).ik
        cls.model = ik.model
        cls.walk_options = dict(cls.policy.options)
        cls.stand = cls.walk_options.pop('bare_stand')
        cls.q0 = np.array(contract['default_q'])
        cls.waist = contract['joint_names'].index('waist_pitch_joint')
        cls.pitch = cls.q0[cls.waist] + np.deg2rad(cls.stand['waist_pitch_deg'])
        data = mujoco.MjData(cls.model)
        data.qpos[:7] = [0, 0, 1, 1, 0, 0, 0]
        data.qpos[ik.qadr] = cls.q0
        mujoco.mj_forward(cls.model, data)
        cls.width = data.xpos[ik.feet[0], 1] - data.xpos[ik.feet[1], 1]

    def preview(self, options=None):
        return OmniPreview(self.policy.calibration, self.policy.options if options is None else options,
                           model=self.model)

    def assert_stand(self, b):
        self.assertEqual(b.kind, 'stand')
        local = yaw_rot(b.yaw)[:2, :2].T
        span = local @ (b.feet[0, :2] - b.feet[1, :2])
        self.assertAlmostEqual(span[1], self.width, places=9)
        cop = local @ (b.cop - b.feet[:, :2].mean(0))
        np.testing.assert_allclose(cop, [self.stand['x_cop'], self.stand['y_cop']], atol=1e-10)

    def test_zero_command_and_first_horizon(self):
        p = self.preview()
        self.assert_stand(p.blocks[0])
        self.assertEqual(p.intent, ZERO)
        self.assertEqual(p.speed, 0.)
        self.assertGreater(self.pitch, self.q0[self.waist])
        start = round(self.stand['entry_s'] / dt)
        np.testing.assert_allclose(p.com_at(0) - p.feet[0, :, :2].mean(0),
                                   [self.stand['entry_x_cop'], 0.], atol=1e-9)
        np.testing.assert_allclose(p.com_at(start), p.com[start], atol=1e-9)
        np.testing.assert_allclose(p.goal(start+5), p.goal(150), rtol=0., atol=1e-7)
        self.assertTrue(all(b.kind == 'stand' for b in p.blocks))
        np.testing.assert_allclose(p.com - p.blocks[0].cop, 0., atol=1e-10)
        expected = self.q0.copy()
        expected[self.waist] = self.pitch
        roll = contract['joint_names'].index('waist_roll_joint')
        expected[roll] += np.deg2rad(self.stand['waist_roll_deg'])
        q = np.asarray(p.joints)
        np.testing.assert_allclose(q[0, 12:], self.q0[12:], atol=1e-7)
        np.testing.assert_allclose(q[start:, 12:] - expected[12:], 0., atol=1e-7)
        self.assertLessEqual(np.max(np.abs(np.diff(q[:, self.waist]))) / dt, .2 + 1e-6)
        self.assertTrue(np.all(np.diff(q[:, self.waist]) >= 0.))
        self.assertTrue(np.all(np.abs(np.diff(q, axis=0)) <= p.ik.frame_step + 1e-6))
        p.goal(410)
        frame = p.trim_history(410)
        self.assertLess(frame, 410)
        self.assertEqual(p.entry_frames, 0)
        self.assertAlmostEqual(p.stand_weight[0], 1.)
        np.testing.assert_allclose(p.com_at(0), p.com[0], atol=1e-9)
        np.testing.assert_allclose(p.goal(frame), p.goal(frame+10), rtol=0., atol=1e-7)

    def test_standing_ik_contact_and_yaw_only_policy(self):
        p = self.preview()
        p.goal(65)
        d = mujoco.MjData(self.model)
        d.qpos[:3] = p.positions[65]
        half = np.deg2rad(self.stand['ik_roll_deg']) / 2
        d.qpos[3:7] = [np.cos(half), np.sin(half), 0., 0.]
        d.qpos[p.ik.qadr] = p.joints[65]
        mujoco.mj_forward(self.model, d)
        np.testing.assert_allclose(d.xpos[p.ik.feet], p.feet[65], atol=3e-5)
        np.testing.assert_allclose(d.xmat[p.ik.feet].reshape(2, 3, 3),
                                   p.fixed_foot_rotation, atol=5e-5)
        np.testing.assert_allclose(d.subtree_com[p.ik.pelvis, :2], p.com[65], atol=3e-5)
        self.assertAlmostEqual(p.angles[65], 0.)
        np.testing.assert_allclose(p.goal(65).reshape(contract['goal_frames'], -1)[0, 3:9],
                                   np.eye(3)[:, :2].ravel(), atol=1e-7)

    def test_walking_calibration_unchanged(self):
        # Canonical V1 tables exclude the stand settings. Keep this check independent
        # of the two planners below, which both consume this package's walking data.
        def digest(table):
            payload = json.dumps(table, sort_keys=True, separators=(',', ':')).encode()
            return hashlib.sha256(payload).hexdigest()

        self.assertEqual(digest(self.policy.calibration['anchors']),
                         'b2a2929ea25bfe0c66fbe38a417bf46a327746d2865df826b1040dfb00e2a617')
        self.assertEqual(digest(self.walk_options),
                         '18b528bb185584525557222b234b20ba1506ad3a3b1cdf5a1c203971f61ad1a6')

    def test_footprints_braking_and_local_parking_center(self):
        for cmd in [(.05, 0., 0.), (.1, 0., 0.), (.4, 0., 0.), (-.05, 0., 0.), (-.3, 0., 0.),
                    (0., .05, 0.), (0., -.05, 0.), (0., .3, 0.), (0., -.3, 0.),
                    (0., 0., .15), (0., 0., -.15)]:
            with self.subTest(cmd=cmd):
                ref, p = self.preview(self.walk_options), self.preview()
                np.testing.assert_allclose(p.walk_feet, ref.ik.neutral_feet, atol=1e-10)
                self.assertLess(np.ptp(p.walk_feet[:, 1]), self.width)
                for planner in (p, ref):
                    planner.command(0, cmd)
                shift0, shift1 = [next(b for b in plan.blocks if b.kind == 'shift')
                                  for plan in (ref, p)]
                self.assertEqual(shift1.end - shift1.start, round(self.stand['first_hold_s'] / dt))
                self.assertEqual(shift0.end - shift0.start, round(ref.recipe(cmd).first_hold / dt))
                # Align the braking request with the same stride in both previews.
                delta = shift1.end - shift0.end
                self.assertGreater(delta, 0)
                ref.command(160, ZERO)
                p.command(160 + delta, ZERO)
                old, new = [[b for b in plan.blocks if b.kind in ('walk', 'brake')]
                            for plan in (ref, p)]
                self.assertEqual(len(old), len(new))
                self.assertGreater(len(new), 3)
                self.assertEqual([b.kind for b in new[-2:]], ['brake', 'brake'])
                for i, (a, b) in enumerate(zip(old, new)):
                    self.assertEqual((a.start + delta, a.end + delta, a.side, a.kind), (b.start, b.end, b.side, b.kind))
                    # The other foot retains the full Q0 width until its first step.
                    np.testing.assert_allclose(b.feet[b.side], a.feet[a.side], atol=1e-10)
                    np.testing.assert_allclose(b.cop, a.cop, atol=1e-10)
                    if i:
                        np.testing.assert_allclose(b.feet, a.feet, atol=1e-10)
                        np.testing.assert_allclose(b.transfer, a.transfer, atol=1e-10)
                before = next(b for b in ref.blocks if b.kind == 'gather')
                stop = next(b for b in p.blocks if b.kind == 'gather')
                local = yaw_rot(stop.yaw)[:2, :2].T
                separation = local @ (stop.feet[stop.side, :2] - stop.feet[1-stop.side, :2])
                nominal = p.ik.neutral_feet[stop.side, 0] - p.ik.neutral_feet[1-stop.side, 0]
                trim = self.stand['gather_trim_r' if stop.side else 'gather_trim_l']
                self.assertAlmostEqual(separation[0]-nominal, trim, places=8)
                self.assertAlmostEqual(stop.swing_end, before.swing_end)
                self.assertEqual(stop.end - before.end - delta, round(self.stand['transfer_extra_s'] / dt))
                if cmd[2]:
                    self.assertGreater(stop.yaw * np.sign(cmd[2]), .1)
                self.assert_stand(p.phase(stop.end))
                for b in p.blocks:
                    if b.start >= stop.end:
                        self.assert_stand(b)
                        np.testing.assert_array_equal(b.feet, stop.feet)
                        np.testing.assert_array_equal(b.cop, stop.cop)

    def test_both_gather_feet_and_settling_in_heading_frame(self):
        sides = set()
        for duration in (225, 250):
            p = self.preview()
            p.command(0, (0., 0., .15))
            p.command(duration, ZERO)
            stop = next(b for b in p.blocks if b.kind == 'gather')
            sides.add(stop.side)
            last = stop.end + round(self.stand['settle_s'] / dt)
            p.extend(last + 10)
            p.rebuild()
            expected = self.stand['settle_x_r' if stop.side else 'settle_x_l']
            forward = yaw_rot(stop.yaw)[:2, 0]
            correction = p.settle_offset
            touchdown = stop.start + int(stop.swing_end / dt)
            np.testing.assert_allclose(correction[:touchdown+1], 0., atol=1e-9)
            np.testing.assert_allclose(p.com_at(stop.end)-p.com[stop.end], expected*forward, atol=1e-9)
            np.testing.assert_allclose(correction[last:], 0., atol=1e-9)
            self.assertTrue(np.all(np.diff(abs(correction[stop.end:last+1] @ forward)) <= 1e-10))
        self.assertEqual(sides, {0, 1})

    def test_insufficient_waist_transfer_is_rejected(self):
        for key in ('first_hold_s', 'entry_s'):
            short = dict(self.stand, **{key: .55})
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                self.preview(dict(self.walk_options, bare_stand=short))

    def test_waist_speed_and_timing_through_turn_stop_restart(self):
        p = self.preview()
        emitted = []
        events = {45: (0., 0., -.15), 155: ZERO, 325: (-.1, 0., 0.)}
        for frame in range(380):
            if frame in events:
                p.command(frame, events[frame])
            # The first goal sample describes frame + 1, with velocity scaled by 0.1.
            goal = p.goal(frame).reshape(contract['goal_frames'], -1)[0]
            emitted.append(goal[15 + len(self.q0) + self.waist] / .1)
        q = np.asarray(p.joints)
        waist = q[:, self.waist]
        roll = contract['joint_names'].index('waist_roll_joint')
        np.testing.assert_allclose(q[:, roll] - self.q0[roll],
                                   (waist-self.q0[self.waist])*self.stand['waist_roll_deg'] /
                                   self.stand['waist_pitch_deg'], atol=1e-7)
        n = len(emitted)
        np.testing.assert_allclose(emitted, (waist[2:n+2] - waist[:n]) / (2 * dt), atol=1e-6)
        self.assertLessEqual(np.max(abs(np.diff(waist))) / dt, .2 + 1e-6)
        self.assertTrue(np.all(np.abs(np.diff(q, axis=0)) <= p.ik.frame_step + 1e-6))
        shifts = [b for b in p.blocks if b.kind == 'shift']
        self.assertEqual(len(shifts), 2)
        stop = next(b for b in p.blocks if b.kind == 'gather')
        touchdown = stop.start + int(stop.swing_end / dt)
        for b in shifts:
            self.assertAlmostEqual(waist[b.start], self.pitch)
            self.assertAlmostEqual(waist[b.end], self.q0[self.waist])
            self.assertTrue(np.all(np.diff(waist[b.start:b.end+1]) <= 0.))
        np.testing.assert_allclose(waist[shifts[0].end:touchdown+1], self.q0[self.waist], atol=1e-7)
        self.assertTrue(np.all(np.diff(waist[touchdown:stop.end+1]) >= 0.))
        np.testing.assert_allclose(waist[stop.end:shifts[1].start+1], self.pitch, atol=1e-7)
        # The waist velocity must also approach zero on both sides of each blend.
        for frame in (shifts[0].start, shifts[0].end, touchdown, stop.end,
                      shifts[1].start, shifts[1].end):
            self.assertLess(max(abs(v) for v in emitted[frame-2:frame+1]), .01)
        self.assert_stand(p.phase(stop.end))


if __name__ == '__main__':
    unittest.main()
