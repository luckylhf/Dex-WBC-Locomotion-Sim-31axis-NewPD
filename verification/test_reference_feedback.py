"""Test the bundled driver's feedback readers without ROS or hardware."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from queue import Empty
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np


COMMON = Path(__file__).resolve().parents[1] / 'Dex-RL-31axis/Deploy_Tienkung/common'
MOTOR_IDS = {
    'leg': [*range(51, 57), *range(61, 67)],
    'waist': [33, 32, 31],
    'head': [1, 2],
    'arm': [*range(11, 18), *range(21, 28)],
}


def load_driver():
    exports = {
        'common': '',
        'common.joystick': 'ControlFlag',
        'common.robot_data': 'RobotData',
        'FSM.fsm_base': '',
        'bodyctrl_msgs.msg': 'MotorStatusMsg CmdMotorCtrl MotorCtrl Imu MotorStatus',
        'geometry_msgs.msg': 'TwistStamped',
        'rclpy': '',
        'rclpy.node': 'Node',
        'rclpy.qos': 'QoSProfile ReliabilityPolicy HistoryPolicy',
        'std_msgs.msg': 'String Float64',
        'transforms3d': '',
        'yaml': '',
    }
    stubs = {name: ModuleType(name) for name in exports}
    for name, attributes in exports.items():
        vars(stubs[name]).update(dict.fromkeys(attributes.split(), object))
    stubs['common'].__path__ = [str(COMMON)]
    stubs['FSM.fsm_base'].FSMStateName = SimpleNamespace(STOP=object())
    spec = spec_from_file_location('common._reference_feedback_driver', COMMON / 'robot_interface.py')
    module = module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        sys.modules.pop('common.body_id_map', None)
        spec.loader.exec_module(module)
    return module


def motor_packet(ids, *, stamp=0):
    rows = [SimpleNamespace(name=motor, pos=.25, speed=.2, current=.3, temperature=32., error=0)
            for motor in ids]
    header = SimpleNamespace(stamp=SimpleNamespace(sec=stamp, nanosec=0))
    return SimpleNamespace(status=rows, header=header)


class ReferenceFeedbackTest(unittest.TestCase):
    def setUp(self):
        module = load_driver()
        module.time = SimpleNamespace(monotonic=lambda: 10.)
        fields = ('q_a_', 'q_dot_a_', 'tau_a_', 'q_a_last', 'qdot_a_last', 'tor_a_last')
        self.data = SimpleNamespace(**{field: np.zeros(37) for field in fields},
                                    temperature_a=np.zeros(31), imu_data_=np.zeros(13))
        self.driver = module.RobotInterfaceImpl(self.data, sim=False)
        self.driver.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=10_000_000_000),
        ))
        self.driver.zero_pos = np.full(31, .05)
        self.driver.zero_offset[:] = .01
        self.driver.motor_dir[15:18] = -1.
        self.driver.ct_scale = np.full(31, 2.)
        self.driver.xsense_roll_offset = .1
        for group, ids in MOTOR_IDS.items():
            self.driver._store_feedback(group, motor_packet(ids))

    def test_strict_reader_checks_age_ids_and_finite_feedback(self):
        driver = self.driver
        self.assertFalse(driver.reference_feedback)
        msg = motor_packet(MOTOR_IDS['head'])
        driver._feedback['head'] = msg, 9.
        with self.assertRaisesRegex(TimeoutError, 'head feedback is older'):
            driver.update_robot_state()

        msg.header.stamp.sec = 1
        driver._store_feedback('head', msg)
        with self.assertRaisesRegex(TimeoutError, 'head sensor sample is older'):
            driver.update_robot_state()
        msg.header.stamp.sec = -1
        with self.assertRaisesRegex(ValueError, 'Invalid head feedback timestamp'):
            driver.update_robot_state()

        driver._store_feedback('head', motor_packet([1]))
        with self.assertRaisesRegex(ValueError, 'head motor feedback IDs'):
            driver.update_robot_state()
        msg = motor_packet(MOTOR_IDS['head'])
        msg.status[0].speed = np.nan
        driver._store_feedback('head', msg)
        with self.assertRaisesRegex(ValueError, 'Non-finite feedback from motor 1'):
            driver.update_robot_state()
        msg.status[0].error = 17
        with self.assertRaisesRegex(ValueError, 'head motor 1 reported firmware error'):
            driver.update_robot_state()

    def test_reference_reader_waits_for_each_first_packet(self):
        self.driver.reference_feedback = True
        del self.driver._feedback['head']
        with self.assertRaisesRegex(Empty, 'imu feedback has not arrived'):
            self.driver.update_sensor_states()
        with self.assertRaisesRegex(Empty, 'head feedback has not arrived'):
            self.driver.update_robot_state()
        self.assertEqual(self.driver.last_received, {})
        np.testing.assert_array_equal(self.data.q_a_, np.zeros(37))

    def test_reference_reader_keeps_raw_ankle_state_and_accepts_cached_packets(self):
        driver, data = self.driver, self.data
        driver.reference_feedback = True
        driver.update_robot_state()
        ankle = driver.id_map.get_index_by_id(55) + driver.floating_base_dof
        # A real control cycle can leave these live fields in serial coordinates.
        data.q_a_[ankle], data.q_dot_a_[ankle], data.tau_a_[ankle] = 3.1, 7., 99.
        leg = motor_packet([51, 999, 51], stamp=-1)
        leg.status[-1].pos = .75
        leg.status[-1].speed = np.nan
        leg.status[-1].error = 17
        driver._feedback['leg'] = leg, 1.
        driver.update_robot_state()
        self.assertEqual(driver.last_received['leg'], 1.)
        self.assertAlmostEqual(data.q_a_[6], .71)
        self.assertTrue(np.isnan(data.q_dot_a_[6]))
        np.testing.assert_allclose([data.q_a_[ankle], data.q_dot_a_[ankle], data.tau_a_[ankle]], [.21, .2, .6])
        np.testing.assert_allclose([data.q_a_[21], data.q_dot_a_[21], data.tau_a_[21]], [-.19, -.2, -.6])

        xyz = SimpleNamespace(x=1., y=2., z=3.)
        imu = SimpleNamespace(euler=SimpleNamespace(yaw=np.nan, pitch=.2, roll=.3),
                              angular_velocity=xyz, linear_acceleration=xyz)
        driver._feedback['imu'] = imu, 1.
        driver.update_sensor_states()
        self.assertEqual(driver.last_received['imu'], 1.)
        self.assertTrue(np.isnan(data.imu_data_[0]))
        self.assertAlmostEqual(data.imu_data_[2], .4)
