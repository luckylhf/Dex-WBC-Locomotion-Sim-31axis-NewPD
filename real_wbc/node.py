"""Run Dex 31-axis WBC on the ROS 2 interface used by Dex-RL."""

import argparse
from inspect import signature
import math
from numbers import Real
from pathlib import Path
from queue import Empty
import sys
import time

from dex_mimic.deployment.joystick import VELOCITY_LIMITS, VELOCITY_STEPS, stick_speed
from .head_mode import HEAD_COMMAND_TOPIC, add_head_argument, check_head_position, head_indices
from .torque_scale import add_torque_scale_argument, torque_scales

MOTOR_TOPICS = ('/leg/cmd_ctrl', '/waist/cmd_ctrl', '/head/cmd_ctrl', '/arm/cmd_ctrl')
HEAD_WRITER_ERROR = 'Another ROS node is publishing head motor commands in isolation mode'
PERIOD = .01
JOY_TIMEOUT = .3
CMD_VEL_TIMEOUT = .5
REQUIRED_MODES = {'STOP', 'ZERO', 'WALKAMP'}
DRIVER_MODES = REQUIRED_MODES | {'BEYONDZERO', 'BEYONDMIMIC', 'MIMIC', 'MIMICDEFAULT'}
CONTROL_FAULTS = (Empty, TimeoutError, ValueError, RuntimeError, FloatingPointError)


def _walk_velocity(joystick, flag):
    """Use the Dex-RL velocity fields in the neutral selector mode only."""
    axes = joystick.joy_map
    if not flag.enable or joystick.check_button_pressed_nums(axes):
        return None
    speeds = flag.x_speed_command, flag.y_speed_command, flag.yaw_speed_command
    if not all(math.isfinite(speed) for speed in speeds):
        return None
    configured = ((-joystick.max_x_minus_speed, joystick.max_x_plus_speed),
                  (-joystick.max_y_speed, joystick.max_y_speed),
                  (-joystick.max_yaw_speed, joystick.max_yaw_speed))
    return tuple(stick_speed(stick, speed, (max(lower, minimum), min(upper, maximum)), step)
                 for stick, speed, (minimum, maximum), (lower, upper), step in zip(
                     (axes.y1, axes.x1, axes.x2), speeds, configured, VELOCITY_LIMITS, VELOCITY_STEPS))


def _twist_velocity(message):
    speeds = message.linear.x, message.linear.y, message.angular.z
    if not all(math.isfinite(speed) for speed in speeds):
        return None
    return tuple(min(upper, max(lower, speed))
                 for speed, (lower, upper) in zip(speeds, VELOCITY_LIMITS))


def _joy_stamp_ns(message):
    stamp = getattr(getattr(message, 'header', None), 'stamp', None)
    return 0 if stamp is None else stamp.sec * 1_000_000_000 + stamp.nanosec


def _joy_valid(message, now_ns=None):
    axes = message.axes
    if len(axes) < 12 or not all(math.isfinite(x) and -1. <= x <= 1. for x in axes[:12]):
        return False
    if any(x not in (-1., 0., 1.) for x in axes[4:12]):
        return False
    if now_ns is None:
        return True
    stamp_ns = _joy_stamp_ns(message)
    return stamp_ns == 0 or 0 <= now_ns - stamp_ns <= round(JOY_TIMEOUT * 1e9)


class _AnkleConversionGuard:
    def _reject_conversion(self):
        raise RuntimeError('The WBC hardware cycle owns ankle conversion')

    ankle_parallel_to_serial = _reject_conversion
    ankle_serial_to_parallel = _reject_conversion


def _driver_joint_name(joint):
    aliases = {'knee_pitch': 'knee', 'elbow_pitch': 'elbow', 'elbow_yaw': 'wrist_yaw'}
    name = joint.removesuffix('_joint')
    if name.startswith(('waist_', 'head_')):
        return name
    base, side = name.rsplit('_', 1)
    return f'{side}_{aliases.get(base, base)}'


def _check_layout(names, mapping):
    from dex_mimic.deployment.motor_layout import motor_layout
    if mapping.whole_motor_nums != len(names):
        raise ValueError('Dex-RL motor count differs from the WBC contract')
    _, ids, _ = motor_layout(names)
    for index, joint in enumerate(names):
        name = _driver_joint_name(joint)
        if mapping.get_index_by_name(name) != index or mapping.get_id_by_index(index) != ids[index]:
            raise ValueError(f'Dex-RL motor order differs from the WBC contract at {joint}')


def _check_config(config, contract):
    if not isinstance(config, dict):
        raise ValueError('Expected a Dex-RL configuration mapping')
    count = len(contract['joint_names'])
    if config.get('sim') is not False or config.get('dt') != PERIOD or config.get('motor_num') != count:
        raise ValueError('Expected a calibrated 31-motor real config (sim=false, dt=0.01) with independent head motors')
    if contract['control_dt'] != 2 * PERIOD:
        raise ValueError('Expected two motor cycles per policy step')

    interface = config.get('robot_interface')
    if not isinstance(interface, dict):
        raise ValueError('Expected a robot_interface configuration mapping')
    if not isinstance(interface.get('clip_actions'), bool) or interface.get('disable_joints', False) is not False:
        raise ValueError('Expected a boolean clip_actions setting and enabled motor commands')
    for field in ('zero_pos', 'ct_scale'):
        values = interface.get(field)
        if not isinstance(values, list) or len(values) != count or not all(_finite_number(x) for x in values):
            raise ValueError(f'Expected {count} finite robot_interface.{field} values')
    if any(x <= 0 for x in interface['ct_scale']):
        raise ValueError('Motor torque feedback scales must be positive')
    if not _finite_number(interface.get('xsense_data_roll_offset')):
        raise ValueError('Expected a finite IMU roll offset')

    fields = ('legs_control_status', 'waist_control_status', 'head_control_status', 'arms_control_status',
              'left_arm_only_status', 'right_arm_only_status')
    for field in fields:
        modes = interface.get(field)
        if not isinstance(modes, list) or not all(isinstance(name, str) and name in DRIVER_MODES for name in modes):
            raise ValueError(f'Invalid robot_interface.{field} mode list')
        if field.endswith('_only_status'):
            if REQUIRED_MODES.intersection(modes):
                raise ValueError(f'Both arms must publish in STOP, ZERO and WALKAMP: {field}')
        elif (field != 'legs_control_status' or modes) and not REQUIRED_MODES.issubset(modes):
            raise ValueError(f'STOP, ZERO and WALKAMP publication required: {field}')

    limits = interface.get('joint_limits')
    if not isinstance(limits, dict):
        raise ValueError('Expected a robot_interface.joint_limits mapping')
    for joint in contract['joint_names']:
        entry = limits.get(_driver_joint_name(joint))
        if not isinstance(entry, dict) or not all(_finite_number(entry.get(key)) for key in ('min', 'max')):
            raise ValueError(f'Expected finite motor limits for {joint}')
        if entry['min'] >= entry['max']:
            raise ValueError(f'Invalid motor limits for {joint}')

    joystick = config.get('joystick')
    speeds = ('max_x_plus_speed', 'max_x_minus_speed', 'max_y_speed', 'max_yaw_speed')
    heights = ('min_height', 'initial_height', 'max_height')
    offsets = ('x_command_offset', 'y_command_offset', 'yaw_command_offset')
    if not isinstance(joystick, dict) or not all(_finite_number(joystick.get(key)) for key in speeds + heights + offsets):
        raise ValueError('Expected finite joystick speed, height and offset calibration')
    if any(joystick[key] < 0 for key in speeds) or not (
            0 < joystick['min_height'] <= joystick['initial_height'] <= joystick['max_height']):
        raise ValueError('Invalid joystick speed or height limits')


def _finite_number(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _configure_states(stop, zero, contract, fixed_head_position=None):
    import numpy as np

    # Reuse the driver's STOP pose latch and ZERO interpolation with NewPD gains.
    # ZERO targets are serial joint angles, independent of encoder calibration.
    count = len(contract['joint_names'])
    for state in (stop, zero):
        if state.motor_num_ != count:
            raise ValueError('STOP and ZERO configurations must match all 31 field motors')
    for field in ('zero_positions_', 'zero_positions_height_', 'kp_pos_', 'kd_pos_'):
        if np.shape(getattr(zero, field, None)) != (count,):
            raise ValueError(f'Expected a 31-axis Dex-RL ZERO field: {field}')
    kp = np.array(contract['kp'], dtype=float)
    kd = np.array(contract['kd'], dtype=float)
    for gains in (kp, kd):
        if gains.shape != (count,) or not np.isfinite(gains).all() or np.any(gains < 0):
            raise ValueError('Invalid NewPD contract gains')
    for name in ('ankle_pitch_l_joint', 'ankle_roll_l_joint', 'ankle_pitch_r_joint', 'ankle_roll_r_joint'):
        if kp[contract['joint_names'].index(name)] <= 0:
            raise ValueError('NewPD requires positive ankle Kp for SPT conversion')
    if not (np.isfinite(zero.interp_step_) and zero.interp_step_ > 0 and 0 < zero.interp_max_ <= 1):
        raise ValueError('Invalid field ZERO interpolation')
    default_q = np.array(contract['default_q'], dtype=float)
    if default_q.shape != (count,) or not np.isfinite(default_q).all():
        raise ValueError('Invalid NewPD ZERO pose')
    if fixed_head_position is not None:
        default_q[head_indices(contract)] = fixed_head_position
    stop.kp_pos_ = kp.copy()
    stop.kd_pos_ = kd.copy()
    zero.zero_positions_ = default_q
    zero.zero_positions_height_ = zero.zero_positions_.copy()
    zero.kp_pos_ = kp
    zero.kd_pos_ = kd


def argument_parser(driver_root=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dex-rl-root', required=driver_root is None, default=driver_root,
                        type=Path, help='Dex-RL checkout containing Deploy_Tienkung')
    parser.add_argument('--config', type=Path, help='Dex-RL real-robot configuration override')
    add_torque_scale_argument(parser)
    add_head_argument(parser)
    parser.add_argument('--walk-button', choices=('a', 'b'), default='b', help='SBUS button that enables WBC (default: b)')
    parser.add_argument('--fault-mode', choices=('reference', 'damping'), default='reference',
                        help='Use Tienkung reference fault handling (default), or NewPD fault damping')
    parser.add_argument('--publish', action='store_true', help='Send commands to the real motor topics')
    return parser


def main(argv=None):
    parser = argument_parser()
    args = parser.parse_args(argv)
    reference = args.fault_mode == 'reference'
    if args.publish and args.disable_head is not None and args.config is None:
        parser.error('Set --config to the robot-specific 31-axis calibration before publishing with --disable-head')

    deploy = args.dex_rl_root.resolve() / 'Deploy_Tienkung'
    config_path = args.config or deploy / 'config/dex_config_real.yaml'
    if not (deploy / 'common/robot_interface.py').is_file() or not config_path.is_file():
        parser.error('Dex-RL Deploy_Tienkung and its real-robot configuration are required')
    import yaml
    from gait import contract
    config = yaml.safe_load(config_path.read_text())
    try:
        _check_config(config, contract)
        scales = torque_scales(args.ct_scale_profile, contract['joint_names'])
        fixed_head_position = check_head_position(args.disable_head, contract)
    except ValueError as error:
        parser.error(str(error))
    sys.path.insert(1, str(deploy))

    from geometry_msgs.msg import Twist
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import Joy

    from common.joystick import JoystickHumanoid
    from common.robot_data import RobotData
    from common.robot_interface import RobotInterfaceImpl
    from FSM.fsm_base import FSMStateName
    from policy.stop.fsm_stop import FSMStateStop
    from policy.zero.fsm_zero import FSMStateZero

    from .control import HardwareCycle, WalkingPolicy

    if reference and not hasattr(RobotInterfaceImpl, 'reference_feedback'):
        parser.error('Reference fault mode requires a driver with 31-axis reference feedback support')
    driver_options = {}
    if fixed_head_position is not None:
        if 'fixed_head_position' not in signature(RobotInterfaceImpl).parameters:
            parser.error('The selected driver does not support --disable-head. Use the bundled Dex-RL-31axis.')
        driver_options['fixed_head_position'] = fixed_head_position

    policy = WalkingPolicy(fixed_head_position=fixed_head_position)
    count = len(contract['joint_names'])
    data = RobotData(count, count + 6)
    data.config_file_ = str(config_path)
    commands_attempted = False

    class WBCMotorInterface(_AnkleConversionGuard, RobotInterfaceImpl):
        reference_feedback = reference

        def load_config(self):
            super().load_config()
            if scales is not None:
                self.ct_scale[:] = scales

        def publish_motor_commands(self, flag):
            nonlocal commands_attempted
            if shared_command_topics():
                raise RuntimeError('Another ROS node is publishing on the Dex-RL motor command topics')
            if not loop.is_damping:
                if outside_head_writer():
                    raise RuntimeError(HEAD_WRITER_ERROR)
                missing_subscribers = missing_command_subscribers()
                if missing_subscribers:
                    raise RuntimeError(f'Missing motor command subscribers: {missing_subscribers}')
            commands_attempted = True
            super().publish_motor_commands(flag)

    interface = WBCMotorInterface(data, str(config_path), sim=False, **driver_options)
    _check_layout(contract['joint_names'], interface.id_map)
    stop = FSMStateStop(data)
    zero = FSMStateZero(data)
    _configure_states(stop, zero, contract, fixed_head_position)
    joystick = JoystickHumanoid(str(config_path), walk_button=args.walk_button)
    joystick.init()
    flag = joystick.get_joy_flag()
    flag.fsm_state_command = 'gotoSTOP'

    rclpy.init(args=[])
    node = rclpy.create_node('dex_wbc_real')
    try:
        interface.init(node, publish_commands=args.publish)
        node.get_logger().info(f'Feedback torque scale profile: {args.ct_scale_profile}')
        node.get_logger().info(f'Fault mode: {args.fault_mode}')
        command_topics = set(MOTOR_TOPICS)
        if fixed_head_position is not None:
            command_topics.remove(HEAD_COMMAND_TOPIC)
            node.get_logger().warning(f'Head motor I/O skipped. Using fixed joint angles {fixed_head_position} rad.')
        topics = {publisher.topic_name for publisher in node.publishers}
        missing = command_topics - topics if args.publish else set()
        if missing:
            raise RuntimeError(f'Dex-RL driver is missing motor publishers: {sorted(missing)}')
        if fixed_head_position is not None and HEAD_COMMAND_TOPIC in topics:
            raise RuntimeError('Head isolation must not register a head motor command publisher')
        if not args.publish and topics.intersection(MOTOR_TOPICS):
            raise RuntimeError('Shadow mode must not register motor command publishers')
        if reference:
            policy.on_inference_error = lambda error: node.get_logger().warning(
                f'ONNX inference failed, reusing the buffered action: {error}')
        loop = HardwareCycle(interface, stop, zero, policy, FSMStateName,
                             publish=args.publish, reference=reference, fixed_head_position=fixed_head_position)
        button_axis = 8 if args.walk_button == 'a' else 9
        joy_time = None
        joy_stamp_ns = 0
        joy_velocity = None
        remote_velocity = None
        remote_time = None
        walk_pressed = False
        d_pressed = False
        zero_requested = False
        stop_requested = False
        wbc_requested = False
        started = False
        fault = None
        damping_error = None
        start = time.monotonic()

        def shared_command_topics():
            # The NewPD damping mode checks command ownership for active motors.
            return not reference and args.publish and any(node.count_publishers(topic) > 1 for topic in command_topics)

        def outside_head_writer():
            # Isolation relies on the head remaining fixed regardless of the fault mode.
            return args.publish and fixed_head_position is not None and node.count_publishers(HEAD_COMMAND_TOPIC) > 0

        def missing_command_subscribers():
            if reference or not args.publish:
                return []
            return [topic for topic in sorted(command_topics) if node.count_subscribers(topic) == 0]

        def latch_fault(reason):
            nonlocal fault, zero_requested, stop_requested, wbc_requested, remote_velocity
            if fault != reason:
                node.get_logger().warning(f'{reason}. Press D again with fresh feedback to re-enter ZERO.')
            fault = reason
            zero_requested = stop_requested = wbc_requested = False
            remote_velocity = None
            flag.fsm_state_command = 'gotoSTOP'
            loop.enter_damping()

        def send_damping():
            nonlocal damping_error
            if not (started or commands_attempted) or shared_command_topics():
                return
            try:
                loop.damping_stop(flag)
            except CONTROL_FAULTS as error:
                if damping_error != str(error):
                    damping_error = str(error)
                    node.get_logger().error(f'Damping command could not be sent: {error}')
            else:
                damping_error = None

        def joy_fresh(now):
            return joy_time is not None and now - joy_time <= JOY_TIMEOUT

        def remote_allowed(now):
            return (fault is None and loop.walk_ready and joy_fresh(now) and joy_velocity is not None
                    and flag.enable and not joystick.check_button_pressed_nums(joystick.joy_map)
                    and flag.fsm_state_command == 'gotoWALKAMP' and not stop_requested)

        def receive_joy(message):
            nonlocal joy_time, joy_stamp_ns, joy_velocity, walk_pressed, d_pressed
            nonlocal zero_requested, stop_requested, wbc_requested, remote_velocity
            # The reference uses SBUS in arrival order, without a source timestamp watchdog.
            clock_ns = None if reference else node.get_clock().now().nanoseconds
            if not _joy_valid(message, clock_ns):
                return
            stamp_ns = 0 if reference else _joy_stamp_ns(message)
            if stamp_ns and stamp_ns <= joy_stamp_ns:
                return
            now = time.monotonic()
            if joy_time is not None and not joy_fresh(now):
                remote_velocity = None
                if not reference:
                    latch_fault('Joy timed out')
            if stamp_ns:
                joy_stamp_ns = stamp_ns
            joy_time = now - (clock_ns - stamp_ns) / 1e9 if stamp_ns else now

            d_down = message.axes[11] == 1.
            walk_down = message.axes[button_axis] == 1.
            d_edge, walk_edge = d_down and not d_pressed, walk_down and not walk_pressed
            d_pressed, walk_pressed = d_down, walk_down
            joystick.joy_map_read(message)
            joystick.joy_flag_update()
            velocity = _walk_velocity(joystick, flag)
            if not reference or velocity is not None:
                joy_velocity = velocity
            if not flag.enable and not reference:
                latch_fault('Joystick disabled control')
                return
            # In reference mode F freezes the last walk velocity. C still has priority.
            if message.axes[10] == 1.:
                stop_requested = True
                zero_requested = False
                wbc_requested = False
            elif d_edge and flag.fsm_state_command == 'gotoZERO':
                zero_requested = True
            if flag.fsm_state_command != 'gotoWALKAMP':
                wbc_requested = False
            elif walk_edge and velocity is not None:
                wbc_requested = True
            if not remote_allowed(now):
                remote_velocity = None

        def receive_twist(message):
            nonlocal remote_velocity, remote_time
            now = time.monotonic()
            remote_velocity = _twist_velocity(message) if remote_allowed(now) else None
            remote_time = now

        def tick():
            nonlocal started, fault, zero_requested, stop_requested, wbc_requested, remote_velocity
            now = time.monotonic()
            if shared_command_topics():
                latch_fault('Another ROS node is publishing on the Dex-RL motor command topics')
                return
            if outside_head_writer():
                if reference:
                    raise RuntimeError(HEAD_WRITER_ERROR)
                latch_fault(HEAD_WRITER_ERROR)
                send_damping()
                return
            if joy_time is None:
                return
            if not reference and not joy_fresh(now):
                latch_fault('Joy timed out')
                send_damping()
                return
            if started or zero_requested or commands_attempted:
                missing_subscribers = missing_command_subscribers()
                if missing_subscribers:
                    latch_fault(f'Missing motor command subscribers: {missing_subscribers}')
                    send_damping()
                    return
            if stop_requested:
                flag.fsm_state_command = 'gotoSTOP'
                zero_requested = wbc_requested = stop_requested = False
            rearming = zero_requested and flag.enable and flag.fsm_state_command == 'gotoZERO'
            zero_requested = False
            if fault is not None and not rearming:
                send_damping()
                return
            if not started and not rearming:
                return
            try:
                previous = loop.phase
                requested, wbc_requested = wbc_requested, False
                if remote_velocity is not None and (not remote_allowed(now) or now - remote_time > CMD_VEL_TIMEOUT):
                    remote_velocity = None
                velocity = remote_velocity if remote_velocity is not None else joy_velocity
                if flag.fsm_state_command != 'gotoWALKAMP':
                    velocity = None
                loop.step(flag, now - start, wbc_requested=requested, walk_command=velocity)
                started = True
                fault = None
                if previous != loop.phase:
                    remote_velocity = None
                    phase = 'WBC' if loop.phase == FSMStateName.WALKAMP else loop.phase.name
                    node.get_logger().info(f'Entered {phase}')
                elif requested and loop.phase == FSMStateName.ZERO:
                    node.get_logger().warning(
                        f'ZERO is not ready. Wait for it to settle, then press {args.walk_button.upper()} again.')
            except CONTROL_FAULTS as error:
                if reference:
                    if isinstance(error, Empty):
                        # Retry initial ZERO once every active feedback group has a first frame.
                        zero_requested = rearming
                        return
                    # An uncaught control error ends the reference loop without a damping frame.
                    raise
                latch_fault(f'{type(error).__name__}: {error}')
                send_damping()

        node.create_subscription(Joy, '/sbus_data', receive_joy, 1)
        node.create_subscription(Twist, '/wbc/cmd_vel', receive_twist, 1)
        node.create_timer(PERIOD, tick)
        node.get_logger().info('Motor publication enabled' if args.publish else 'Shadow mode: motor publication disabled')
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if not reference and args.publish and rclpy.ok():
                send_damping()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
