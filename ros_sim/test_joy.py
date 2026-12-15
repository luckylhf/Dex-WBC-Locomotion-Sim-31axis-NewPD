import struct
import unittest

from ros_sim.joy import ZERO, StartGate, speed_levels, speed_to_stick, velocity


class JoyTest(unittest.TestCase):
    def test_sliders_contain_only_selectable_commands(self):
        self.assertEqual(speed_levels(0)[6:], (0., .05, .10, .15, .20, .25, .30, .35, .40))
        axes = [0.] * 12
        for i, topic_axis in enumerate((2, 3, 0)):
            for speed in speed_levels(i):
                stick = speed_to_stick(i, speed)
                axes[topic_axis] = struct.unpack('=f', struct.pack('=f', stick))[0]
                self.assertEqual(velocity(axes)[i], speed)
            axes[topic_axis] = 0.

    def test_stick_travel_exposes_every_step_with_zero_and_full_scale(self):
        axes = [0.] * 12
        for i, (source, sign) in enumerate(((2, 1), (3, -1), (0, -1))):
            levels = speed_levels(i)
            measured = []
            for tick in range(-100, 101):
                axes[source] = sign * tick / 100
                measured.append(velocity(axes)[i])
            self.assertEqual(tuple(sorted(set(measured))), levels)
            self.assertEqual(measured, sorted(measured))
            self.assertEqual(measured[95:106], [0.] * 11)
            self.assertEqual((measured[0], measured[-1]), (levels[0], levels[-1]))
            axes[source] = 0.

    def test_start_order_and_stop(self):
        axes = [0.] * 12
        axes[2] = .75
        axes[3] = -1/3
        gate = StartGate()
        self.assertEqual(gate.update(axes), ZERO)
        axes[8] = 1.
        self.assertEqual(gate.update(axes), ZERO)  # A alone.
        axes[8], axes[11] = 0., 1.
        self.assertEqual(gate.update(axes), ZERO)  # D prepares.
        self.assertEqual(gate.prepare_requests, 1)
        self.assertEqual(gate.update(axes), ZERO)  # Holding D must not repeat the reset.
        self.assertEqual(gate.prepare_requests, 1)
        axes[8] = 1.
        self.assertEqual(gate.update(axes), ZERO)  # Pressing A while holding D.
        axes[11] = 0.
        self.assertEqual(gate.update(axes), ZERO)  # The old A press cannot arm motion.
        axes[8] = 0.
        self.assertEqual(gate.update(axes), ZERO)
        axes[8] = 1.
        self.assertEqual(gate.update(axes), (.30, .10, 0.))
        axes[8] = 0.
        self.assertEqual(gate.update(axes), (.30, .10, 0.))
        axes[7] = -1.
        self.assertEqual(gate.update(axes), ZERO)  # F retains its zero command.
        axes[7] = 0.
        self.assertEqual(gate.update(axes), (.30, .10, 0.))
        axes[10] = 1.
        self.assertEqual(gate.update(axes), ZERO)
        self.assertTrue(gate.stopped)
        axes[10], axes[8] = 0., 1.
        self.assertEqual(gate.update(axes), ZERO)
        axes[8], axes[11] = 0., 1.
        self.assertEqual(gate.update(axes), ZERO)
        self.assertEqual(gate.prepare_requests, 2)
        self.assertFalse(gate.stopped)

    def test_held_d_cannot_unlock_c(self):
        gate = StartGate()
        axes = [0.] * 12
        axes[11] = 1.
        gate.update(axes)
        axes[10] = 1.
        gate.update(axes)
        axes[10] = 0.
        gate.update(axes)
        self.assertTrue(gate.stopped)
        self.assertFalse(gate.prepared)
        self.assertEqual(gate.prepare_requests, 1)
        axes[11] = 0.
        gate.update(axes)
        axes[11] = 1.
        gate.update(axes)
        self.assertFalse(gate.stopped)
        self.assertTrue(gate.prepared)
        self.assertEqual(gate.prepare_requests, 2)


if __name__ == '__main__':
    unittest.main()
