"""Exercise the bundled 31-axis driver's ROS I/O without vendor hardware."""

from importlib import import_module
from pathlib import Path
import sys
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np


DEPLOY = Path(__file__).resolve().parents[1] / 'Dex-RL-31axis' / 'Deploy_Tienkung'
BODY_IDS = {
    'leg': [*range(51, 57), *range(61, 67)],
    'waist': [33, 32, 31],
    'arm': [*range(11, 18), *range(21, 28)],
}
PHASES = ('STOP', 'ZERO', 'WALKAMP')


def stamp():
    return SimpleNamespace(sec=0, nanosec=0)


class MotorCommandPacket:
    def __init__(self):
        self.header = SimpleNamespace(stamp=None)
        self.cmds = []


class RecordingNode:
    def __init__(self):
        self.subscriptions = {}
        self.packets = {}

    def create_subscription(self, _message_type, topic, callback, _qos):
        self.subscriptions[topic] = callback
        return callback

    def create_publisher(self, _message_type, topic, _qos):
        self.packets[topic] = []
        return SimpleNamespace(publish=self.packets[topic].append)

    def get_logger(self):
        return SimpleNamespace(info=lambda _message: None)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0, to_msg=stamp))


def stub_modules():
    specs = {
        'common': {'__path__': [str(DEPLOY / 'common')]},
        'FSM': {'__path__': [str(DEPLOY / 'FSM')]},
        'rclpy': {},
        'rclpy.node': {'Node': RecordingNode},
        'rclpy.qos': {'QoSProfile': SimpleNamespace, 'ReliabilityPolicy': object, 'HistoryPolicy': object},
        'bodyctrl_msgs': {},
        'bodyctrl_msgs.msg': {'MotorStatusMsg': object, 'CmdMotorCtrl': MotorCommandPacket,
                              'MotorCtrl': SimpleNamespace, 'Imu': object, 'MotorStatus': object},
        'sensor_msgs': {},
        'sensor_msgs.msg': {'Joy': object},
        'std_msgs': {},
        'std_msgs.msg': {'String': object, 'Float64': object},
        'geometry_msgs': {},
        'geometry_msgs.msg': {'TwistStamped': object},
        'scipy': {},
        'scipy.spatial': {},
        'scipy.spatial.transform': {'Rotation': object},
        'transforms3d': {},
        'yaml': {},
    }
    modules = {}
    for name, attributes in specs.items():
        module = ModuleType(name)
        vars(module).update(attributes)
        modules[name] = module
    return modules


def configure_driver(driver):
    """Use simple nonzero encoder calibration without loading ROS/XOS dependencies."""
    driver.sim = False
    driver.zero_pos = np.full(31, .05)
    driver.zero_offset[:] = .01
    driver.motor_dir[15:18] = -1.
    driver.ct_scale = np.full(31, 2.)
    driver.clip_actions = False
    driver.disable_joints_ = False
    driver._load_control_status({
        'legs_control_status': list(PHASES),
        'waist_control_status': list(PHASES),
        'head_control_status': list(PHASES),
        'arms_control_status': list(PHASES),
        'left_arm_only_status': [],
        'right_arm_only_status': [],
    })


def motor_status(ids, *, bad_motor=None):
    rows = [
        SimpleNamespace(name=motor_id, pos=.25, speed=np.nan if motor_id == bad_motor else .2,
                        current=.3, temperature=32., error=0)
        for motor_id in ids
    ]
    return SimpleNamespace(status=rows, header=SimpleNamespace(stamp=stamp()))


class HeadIsolationTest(unittest.TestCase):
    def setUp(self):
        modules = patch.dict(sys.modules, stub_modules())
        modules.start()
        self.addCleanup(modules.stop)
        self.driver_type = import_module('common.robot_interface').RobotInterfaceImpl
        self.data = import_module('common.robot_data').RobotData(31, 37)
        self.states = import_module('FSM.fsm_base').FSMStateName
        self.node = RecordingNode()

    def make_driver(self, **options):
        driver = self.driver_type(self.data, sim=False, **options)
        with patch.object(self.driver_type, 'load_config', configure_driver):
            driver.init(self.node)
        for group, ids in BODY_IDS.items():
            self.node.subscriptions[f'/{group}/status'](motor_status(ids))
        return driver

    def test_isolation_ignores_only_head_status_and_never_registers_head_commands(self):
        fixed_head = (.22, -.17)
        driver = self.make_driver(fixed_head_position=fixed_head)
        self.assertEqual(driver.id_map.whole_motor_nums, 31)
        self.assertEqual(set(self.node.subscriptions), {'/leg/status', '/waist/status', '/arm/status', '/imu/status'})
        self.assertEqual(set(self.node.packets), {'/leg/cmd_ctrl', '/waist/cmd_ctrl', '/arm/cmd_ctrl'})

        driver.update_robot_state()
        np.testing.assert_array_equal(self.data.get_joint_pos()[15:17], np.asarray(fixed_head, dtype=np.float32))
        np.testing.assert_array_equal(self.data.q_dot_a_[21:23], [0., 0.])
        np.testing.assert_array_equal(self.data.tau_a_[21:23], [0., 0.])
        self.assertEqual(set(driver.last_received), set(BODY_IDS))
        np.testing.assert_allclose(
            [self.data.q_a_[23], self.data.q_dot_a_[23], self.data.tau_a_[23]], [-.19, -.2, -.6],
        )

        # Even a bad sample queued directly cannot substitute for the modeled head coordinates.
        driver._head_motor_status_callback(motor_status([1, 2], bad_motor=1))
        driver.update_robot_state()
        np.testing.assert_array_equal(self.data.q_a_[21:23], fixed_head)
        self.assertNotIn('head', driver.last_received)

        flag = import_module('common.control_flag').ControlFlag()
        self.data.q_d_[6:] = np.arange(31) * .001
        for count, phase in enumerate(PHASES, start=1):
            with self.subTest(phase=phase):
                driver.update_param(current_state=self.states[phase])
                driver.publish_motor_commands(flag)
                for group, ids in BODY_IDS.items():
                    packets = self.node.packets[f'/{group}/cmd_ctrl']
                    self.assertEqual(len(packets), count)
                    self.assertEqual([command.name for command in packets[-1].cmds], ids)
                self.assertAlmostEqual(self.node.packets['/arm/cmd_ctrl'][-1].cmds[0].pos, .017)
        self.assertNotIn('/head/cmd_ctrl', self.node.packets)

        self.node.subscriptions['/arm/status'](motor_status([*BODY_IDS['arm'], 1], bad_motor=1))
        with self.assertRaisesRegex(ValueError, 'arm motor feedback IDs'):
            driver.update_robot_state()
        self.node.subscriptions['/arm/status'](motor_status(BODY_IDS['arm'], bad_motor=11))
        last_position = self.data.q_a_.copy()
        with self.assertRaisesRegex(ValueError, 'Non-finite feedback from motor 11'):
            driver.update_robot_state()
        np.testing.assert_array_equal(self.data.q_a_, last_position)

    def test_reference_isolation_uses_cached_body_and_quarantines_misrouted_head_ids(self):
        fixed_head = (.22, -.17)
        driver = self.make_driver(fixed_head_position=fixed_head)
        driver.reference_feedback = True
        driver.xsense_roll_offset = .1
        cached_at = time.monotonic() - 10.
        for group, ids in BODY_IDS.items():
            msg = motor_status(ids)
            del msg.header
            driver._feedback[group] = msg, cached_at
        arm = driver._feedback['arm'][0]
        rogue_head = motor_status([1, 2], bad_motor=1).status
        rogue_head[1].pos = 1.
        rogue_head[1].error = 17
        arm.status.extend(rogue_head)
        driver._head_motor_status_callback(motor_status([1, 2], bad_motor=2))
        xyz = SimpleNamespace(x=0., y=0., z=0.)
        imu = SimpleNamespace(euler=SimpleNamespace(yaw=0., pitch=0., roll=.2),
                              angular_velocity=xyz, linear_acceleration=xyz)
        driver._feedback['imu'] = imu, cached_at
        driver.update_sensor_states()
        driver.update_robot_state()

        self.assertEqual(driver.last_received, dict.fromkeys((*BODY_IDS, 'imu'), cached_at))
        self.assertAlmostEqual(self.data.imu_data_[2], .3)
        np.testing.assert_array_equal(self.data.q_a_[21:23], fixed_head)
        np.testing.assert_array_equal(self.data.q_a_last[21:23], fixed_head)
        np.testing.assert_array_equal(self.data.q_dot_a_[21:23], [0., 0.])
        np.testing.assert_array_equal(self.data.tau_a_[21:23], [0., 0.])
        np.testing.assert_array_equal(self.data.temperature_a[15:17], [0., 0.])
        np.testing.assert_allclose(
            [self.data.q_a_[23], self.data.q_dot_a_[23], self.data.tau_a_[23]], [-.19, -.2, -.6],
        )
        self.assertNotIn('/head/status', self.node.subscriptions)
        self.assertNotIn('/head/cmd_ctrl', self.node.packets)

    def test_standard_driver_rejects_bad_head_and_sends_both_head_ids(self):
        driver = self.make_driver()
        head_status = self.node.subscriptions['/head/status']
        with self.assertRaisesRegex(TimeoutError, 'head feedback is absent'):
            driver.update_robot_state()
        head_status(motor_status([1, 2], bad_motor=2))
        with self.assertRaisesRegex(ValueError, 'Non-finite feedback from motor 2'):
            driver.update_robot_state()
        head_status(motor_status([1, 2]))
        driver.update_robot_state()
        self.assertIn('head', driver.last_received)

        flag = import_module('common.control_flag').ControlFlag()
        driver.publish_motor_commands(flag)
        packet, = self.node.packets['/head/cmd_ctrl']
        self.assertEqual([command.name for command in packet.cmds], [1, 2])
