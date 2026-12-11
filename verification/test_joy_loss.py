"""Exercise the real node's SBUS and Twist callbacks without ROS or hardware."""

from contextlib import redirect_stdout
from enum import Enum, auto
import io
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

from real_wbc import control, node


DRIVER = Path(__file__).resolve().parents[1] / 'Dex-RL-31axis'
JOYSTICK_CONFIG = {
    'initial_height': .95, 'min_height': .79, 'max_height': .99,
    'x_command_offset': 0., 'y_command_offset': 0., 'yaw_command_offset': 0.,
    'max_x_plus_speed': .4, 'max_x_minus_speed': .3,
    'max_y_speed': .3, 'max_yaw_speed': .45,
}


class Phase(Enum):
    STOP = auto()
    ZERO = auto()
    WALKAMP = auto()


class FakeDriver:
    def __init__(self, _data, _config, sim):
        from common.body_id_map import BodyServoIdMap

        self.id_map = BodyServoIdMap()
        self.id_map.body_can_id_map_init()

    def init(self, ros_node, *, publish_commands):
        self.ros_node = ros_node
        if publish_commands:
            ros_node.publishers.extend(SimpleNamespace(topic_name=topic) for topic in node.MOTOR_TOPICS)

    def publish_motor_commands(self, flag):
        self.ros_node.command_count += 1


class FakeCycle:
    def __init__(self, interface, _stop, _zero, _policy, states, *, publish):
        self.interface = interface
        self.phase = states.STOP
        self.publish = publish
        self.is_damping = False
        self.feedback_error = None
        self.commands = []

    @property
    def walk_ready(self):
        return self.phase == Phase.WALKAMP

    def step(self, flag, _elapsed, *, wbc_requested, walk_command):
        if self.feedback_error is not None:
            raise self.feedback_error
        self.is_damping = False
        if flag.fsm_state_command == 'gotoZERO':
            self.phase = Phase.ZERO
        elif flag.fsm_state_command == 'gotoSTOP':
            self.phase = Phase.STOP
        elif self.phase == Phase.ZERO and wbc_requested:
            self.phase = Phase.WALKAMP
        self.commands.append((self.phase, walk_command))
        if self.publish:
            self.interface.publish_motor_commands(flag)

    def enter_damping(self):
        self.is_damping = True
        self.phase = Phase.STOP

    def damping_stop(self, flag):
        self.enter_damping()
        self.commands.append(('damping', None))
        if self.publish:
            self.interface.publish_motor_commands(flag)


class FakeRosNode:
    def __init__(self):
        self.now = 10.
        self.publishers = []
        self.subscriptions = {}
        self.command_count = 0
        self.warnings = []

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round(self.now * 1e9)))

    def get_logger(self):
        return SimpleNamespace(info=lambda _text: None, warning=self.warnings.append, error=self.warnings.append)

    def count_publishers(self, _topic):
        return 1

    def count_subscribers(self, _topic):
        return 1

    def create_subscription(self, _type, topic, callback, _depth):
        self.subscriptions[topic] = callback

    def create_timer(self, _period, callback):
        self.tick = callback

    def destroy_node(self):
        pass

    def joy(self, *, d=0., b=0., c=0., f=0., forward=0., age=0.):
        self.now += .01
        axes = [0., 0., forward, 0., 0., 0., 0., f, 0., b, c, d]
        sec, nanosec = divmod(round((self.now - age) * 1e9), 1_000_000_000)
        header = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec))
        self.subscriptions['/sbus_data'](SimpleNamespace(header=header, axes=axes))

    def twist(self, forward):
        message = SimpleNamespace(linear=SimpleNamespace(x=forward, y=0.), angular=SimpleNamespace(z=0.))
        self.subscriptions['/wbc/cmd_vel'](message)

    def engage_walk(self):
        self.joy(d=1.)
        self.tick()
        self.joy()
        self.tick()
        self.joy(b=1.)
        self.tick()
        self.joy(forward=.5)
        self.tick()


def stub_modules(ros, spin):
    specs = {
        # Use the deployed joystick parser and motor layout with fake ROS messages.
        'common': {'__path__': [str(DRIVER / 'Deploy_Tienkung' / 'common')]},
        'common.robot_interface': {'RobotInterfaceImpl': FakeDriver},
        'common.robot_data': {'RobotData': lambda *_: SimpleNamespace()},
        'FSM': {},
        'FSM.fsm_base': {'FSMStateName': Phase},
        'policy': {},
        'policy.stop': {},
        'policy.stop.fsm_stop': {'FSMStateStop': lambda _data: object()},
        'policy.zero': {},
        'policy.zero.fsm_zero': {'FSMStateZero': lambda _data: object()},
        'rclpy': {'init': lambda **_: None, 'create_node': lambda _name: ros, 'spin': spin,
                  'ok': lambda: False, 'try_shutdown': lambda: None},
        'rclpy.node': {'Node': FakeRosNode},
        'rclpy.executors': {'ExternalShutdownException': type('ExternalShutdownException', (Exception,), {})},
        'sensor_msgs': {},
        'sensor_msgs.msg': {'Joy': object},
        'geometry_msgs': {},
        'geometry_msgs.msg': {'Twist': object},
        'yaml': {'safe_load': lambda _source: {'joystick': JOYSTICK_CONFIG}},
    }
    modules = {}
    for name, attributes in specs.items():
        module = ModuleType(name)
        vars(module).update(attributes)
        modules[name] = module
    return modules


class JoyLossTest(unittest.TestCase):
    def exercise(self, scenario, *options):
        ros = FakeRosNode()
        cycle = None

        def create_cycle(*args, **kwargs):
            nonlocal cycle
            cycle = FakeCycle(*args, **kwargs)
            return cycle

        def spin(ros_node):
            scenario(ros_node, cycle)

        with (patch.dict(sys.modules, stub_modules(ros, spin)),
              patch.object(sys, 'path', list(sys.path)),
              patch.multiple(node, _check_config=lambda *_: None, _configure_states=lambda *_: None,
                             time=SimpleNamespace(monotonic=lambda: ros.now)),
              patch.multiple(control, HardwareCycle=create_cycle, WalkingPolicy=object),
              redirect_stdout(io.StringIO())):
            node.main(['--dex-rl-root', str(DRIVER), '--ct-scale-profile', 'config', '--publish', *options])

    def test_default_holds_sbus_after_timeout_and_clears_remote_velocity(self):
        def scenario(ros, cycle):
            ros.tick()
            ros.joy(d=1., age=.5)
            ros.tick()
            self.assertEqual(cycle.commands, [])
            self.assertEqual(ros.command_count, 0)

            ros.engage_walk()
            self.assertEqual(cycle.commands[-1], (Phase.WALKAMP, (.2, 0., 0.)))
            ros.twist(.35)
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.WALKAMP, (.35, 0., 0.)))

            ros.now += .4
            ros.joy(b=1., forward=1., age=.5)
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.WALKAMP, (.2, 0., 0.)))
            ros.twist(.4)
            ros.now += 1.
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.WALKAMP, (.2, 0., 0.)))

            ros.joy(forward=.25)
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.WALKAMP, (.1, 0., 0.)))

            ros.joy(c=1.)
            ros.tick()
            ros.now += .4
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.STOP, None))
            self.assertNotIn(('damping', None), cycle.commands)

        self.exercise(scenario)

    def test_damping_mode_replaces_c_hold_and_requires_new_d_and_b(self):
        def scenario(ros, cycle):
            ros.engage_walk()
            ros.joy(c=1.)
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.STOP, None))
            self.assertFalse(cycle.is_damping)

            ros.now += .4
            ros.tick()
            self.assertEqual(cycle.commands[-1], ('damping', None))
            ros.joy(b=1.)
            ros.tick()
            self.assertEqual(cycle.commands[-1], ('damping', None))

            ros.joy(d=1.)
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.ZERO, None))
            ros.joy(b=1.)
            ros.tick()
            self.assertEqual(cycle.commands[-1], (Phase.WALKAMP, (0., 0., 0.)))

        self.exercise(scenario, '--joy-loss-mode', 'damping')

    def test_hold_last_does_not_bypass_feedback_faults_or_f_disable(self):
        def scenario(ros, cycle):
            ros.engage_walk()
            ros.now += .4
            cycle.feedback_error = TimeoutError('IMU feedback stale')
            ros.tick()
            self.assertEqual(cycle.commands[-1], ('damping', None))
            self.assertTrue(any('IMU feedback stale' in message for message in ros.warnings))
            cycle.feedback_error = None
            ros.tick()
            self.assertEqual(cycle.commands[-1], ('damping', None))

            ros.engage_walk()
            ros.joy(f=-1.)
            ros.tick()
            self.assertEqual(cycle.commands[-1], ('damping', None))
            self.assertTrue(any('Joystick disabled control' in message for message in ros.warnings))

        self.exercise(scenario, '--joy-loss-mode', 'hold-last')
