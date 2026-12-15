import unittest
from types import SimpleNamespace
from unittest.mock import patch

import mujoco
import numpy as np

from ros_sim.worker import Worker


class WorkerClockTest(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string('''
            <mujoco><option timestep=".005" gravity="0 0 0"/>
              <worldbody><body><freejoint/><geom size=".1"/></body></worldbody>
            </mujoco>
        ''')
        self.data = mujoco.MjData(self.model)
        self.worker = Worker.__new__(Worker)
        self.worker.plant = SimpleNamespace(model=self.model, data=self.data, aids=[])
        self.worker.kp = self.worker.kd = np.empty(0, dtype=np.float32)
        self.worker.ticks = 0
        self.worker.substeps = 2
        self.worker.measures = SimpleNamespace(body_steps=0, rub_steps=0, contacts=lambda: (0, 0, 0))
        self.worker.suspension = SimpleNamespace(active=False, apply=lambda _: 0.)
        self.worker.peak_tension = 0.
        self.worker.viewer = None
        self.worker.feedback = lambda: []
        self.worker.requested = self.worker.planned = [(0., 0., 0.)]
        self.worker.stages = ['stand']
        self.worker.record = lambda *_: None

    def test_accepts_normal_step_past_the_old_clock_limit(self):
        self.worker.ticks = 152147
        mujoco.mj_step(self.model, self.data, nstep=2 * self.worker.ticks)
        self.worker.advance([], [], [], [], [])
        self.assertEqual(self.worker.ticks, 152148)
        self.assertGreater(abs(self.data.time - self.worker.ticks * .01), 1e-8)

    def test_rejects_clock_reset_wrong_step_count_and_non_finite_time(self):
        for next_time in (0., 10.005, 10.015, float('nan')):
            with self.subTest(next_time=next_time):
                self.worker.ticks = 1000
                self.data.time = 10.
                with patch.object(mujoco, 'mj_forward', side_effect=lambda *_: setattr(self.data, 'time', next_time)):
                    with self.assertRaisesRegex(FloatingPointError, 'physics clock advanced'):
                        self.worker.advance([], [], [], [], [])

    def test_rejects_non_finite_state(self):
        def corrupt_state(model, data):
            data.qvel[0] = float('nan')

        with patch.object(mujoco, 'mj_forward', side_effect=corrupt_state):
            with self.assertRaisesRegex(FloatingPointError, 'Non-finite MuJoCo position or velocity'):
                self.worker.advance([], [], [], [], [])
