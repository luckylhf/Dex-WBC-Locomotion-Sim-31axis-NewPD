"""Start XOS feedback and the NewPD 31-axis controller."""

from functools import partial
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

MOTOR_GROUPS = ('leg', 'waist', 'head', 'arm')
COMMAND_TOPICS = tuple(f'/{group}/cmd_ctrl' for group in MOTOR_GROUPS)
STATUS_TOPICS = tuple(f'/{group}/status' for group in MOTOR_GROUPS)
FEEDBACK_TOPICS = (*STATUS_TOPICS, '/imu/status', '/sbus_data')


def _check_vendor_stopped():
    result = subprocess.run(
        ['systemctl', 'show', 'proc_manager.service', '-p', 'LoadState', '-p', 'ActiveState'],
        check=True, capture_output=True, text=True, timeout=5,
    )
    state = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
    if state.get('LoadState') != 'loaded' or state.get('ActiveState') != 'inactive':
        raise RuntimeError('Confirm proc_manager.service is inactive before starting XOS hardware.')
    result = subprocess.run(['pgrep', '-x', 'xmigcs|robot_control'], capture_output=True, timeout=5)
    if result.returncode != 1:
        raise RuntimeError('Could not verify that xmigcs and robot_control have exited.')


def _controller_exited(event, context):
    if context.is_shutdown:
        return []
    if event.returncode:
        raise RuntimeError(f'NewPD controller exited with code {event.returncode}.')
    return [EmitEvent(event=Shutdown(reason='NewPD controller exited'))]


def _bringup(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    root = Path(argument('newpd_root')).expanduser().resolve()
    if not (root / 'real_wbc/node.py').is_file():
        raise RuntimeError('Set newpd_root to the extracted NewPD package directory.')
    driver = argument('dex_rl_root') or str(root / 'Dex-RL-31axis')
    config = argument('config')
    profile = argument('ct_scale_profile')
    publish = argument('publish') == 'true'
    fixed_head_position = argument('disable_head').split()
    if publish and not config:
        raise RuntimeError('Set config to the robot-specific 31-axis calibration before enabling publication.')
    python = argument('real_python')
    driver_args = ['--dex-rl-root', driver, '--ct-scale-profile', profile]
    if config:
        driver_args += ['--config', config]
    if fixed_head_position:
        driver_args += ['--disable-head', *fixed_head_position]

    env = {
        **os.environ,
        'PYTHONPATH': os.pathsep.join(filter(None, (str(root), os.environ.get('PYTHONPATH')))),
        'PYTHONNOUSERSITE': '1',
        'OMP_NUM_THREADS': '1',
        'OPENBLAS_NUM_THREADS': '1',
        'MKL_NUM_THREADS': '1',
    }
    vendor_launches = [
        Path(get_package_share_directory(package)) / f'launch/{package}.launch.py'
        for package in ('body_control', 'joystick')
    ]
    for path in vendor_launches:
        if not path.is_file():
            raise RuntimeError(f'Missing XOS launch file: {path}')
    subprocess.run([python, '-m', 'real_wbc.check_env', *driver_args],
                   cwd=root, env=env, check=True)

    controller_args = [*driver_args, '--walk-button', argument('walk_button'),
                       '--fault-mode', argument('fault_mode')]
    if publish:
        controller_args.append('--publish')
    controller = ExecuteProcess(
        cmd=[python, '-m', 'real_wbc.node', *controller_args],
        cwd=str(root), env=env, output='screen', on_exit=_controller_exited,
    )
    # Both modes use the same startup probe. The controller selects the runtime fault handling.
    return _start_when_ready(vendor_launches, controller, publish, head_isolated=bool(fixed_head_position))


def _start_when_ready(vendor_launches, controller, publish, *, head_isolated=False):
    import rclpy
    from bodyctrl_msgs.msg import Imu, MotorStatusMsg
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Joy

    ros_context = Context()
    rclpy.init(args=[], context=ros_context, signal_handler_options=SignalHandlerOptions.NO)
    probe = rclpy.create_node('newpd_bringup', context=ros_context)
    executor = SingleThreadedExecutor(context=ros_context)
    executor.add_node(probe)
    received = {}
    deadline = None
    status_topics = tuple(topic for topic in STATUS_TOPICS if not (head_isolated and topic == '/head/status'))
    feedback_topics = (*status_topics, '/imu/status', '/sbus_data')
    active_commands = tuple(topic for topic in COMMAND_TOPICS if not (head_isolated and topic == '/head/cmd_ctrl'))
    # An abstract socket reserves this host's NewPD bringup without leaving a lock file.
    reservation = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)

    def close_probe():
        if ros_context.ok():
            executor.shutdown()
            probe.destroy_node()
            ros_context.try_shutdown()

    def close(_context):
        close_probe()
        reservation.close()

    def record(topic, _message):
        received[topic] = time.monotonic()

    def wait_for_feedback(_context):
        for _ in feedback_topics:
            executor.spin_once(timeout_sec=0)
        counts = {topic: probe.count_publishers(topic) for topic in feedback_topics}
        conflict = [topic for topic, count in counts.items() if count > 1]
        conflict += [topic for topic in COMMAND_TOPICS if probe.count_publishers(topic)]
        if conflict:
            raise RuntimeError(f'Conflicting ROS publishers: {", ".join(conflict)}')
        now = time.monotonic()
        missing = [topic for topic, count in counts.items()
                   if not count or now - received.get(topic, -float('inf')) > (.3 if topic == '/sbus_data' else .5)]
        if publish:
            missing += [topic for topic in active_commands if not probe.count_subscribers(topic)]
        if not missing:
            close_probe()
            return [LogInfo(msg='XOS feedback received. Starting NewPD 31-axis controller.'), controller]
        if now >= deadline:
            raise RuntimeError(f'Timed out waiting for XOS topics: {", ".join(missing)}')
        return [TimerAction(period=.1, actions=[OpaqueFunction(function=wait_for_feedback)])]

    def start_hardware(_context):
        nonlocal deadline
        _check_vendor_stopped()
        existing_controller = {'dex_wbc_real', 'xmigcs_control_node'}.intersection(probe.get_node_names())
        if existing_controller or any(probe.count_publishers(topic) for topic in COMMAND_TOPICS):
            raise RuntimeError('Stop the existing motor controller before starting NewPD.')
        if (any(probe.count_publishers(topic) for topic in FEEDBACK_TOPICS)
                or any(probe.count_subscribers(topic) for topic in COMMAND_TOPICS)):
            raise RuntimeError('XOS nodes are already running. Use ./run_real.sh --controller-only.')

        for topic in status_topics:
            probe.create_subscription(MotorStatusMsg, topic, partial(record, topic), 10)
        probe.create_subscription(Imu, '/imu/status', partial(record, '/imu/status'), 10)
        probe.create_subscription(Joy, '/sbus_data', partial(record, '/sbus_data'), 1)
        deadline = time.monotonic() + 30
        return [
            *(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path))) for path in vendor_launches),
            OpaqueFunction(function=wait_for_feedback),
        ]

    try:
        reservation.bind('\0dex-newpd-hardware-bringup')
    except OSError as error:
        close(None)
        raise RuntimeError('Could not reserve the host for NewPD hardware bringup.') from error
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=close)])),
        TimerAction(period=2.0, actions=[OpaqueFunction(function=start_hardware)]),
    ]


def generate_launch_description():
    source_root = str(Path(__file__).resolve().parents[3])
    return LaunchDescription([
        DeclareLaunchArgument('newpd_root', default_value=source_root, description='Extracted NewPD package root'),
        DeclareLaunchArgument('real_python', default_value=sys.executable, description='NewPD Jazzy Python interpreter'),
        DeclareLaunchArgument('dex_rl_root', default_value='', description='Driver root, defaults to bundled Dex-RL'),
        DeclareLaunchArgument('config', default_value=os.environ.get('ROBOT_CONFIG', ''),
                              description='Robot-specific 31-axis calibration YAML'),
        DeclareLaunchArgument('ct_scale_profile', default_value='sdk', choices=['sdk', 'legacy', 'config']),
        DeclareLaunchArgument('walk_button', default_value='b', choices=['a', 'b']),
        DeclareLaunchArgument('fault_mode', default_value='reference', choices=['reference', 'damping']),
        DeclareLaunchArgument('publish', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('disable_head', default_value='', description='Fixed head yaw and pitch in radians'),
        OpaqueFunction(function=_bringup),
    ])
