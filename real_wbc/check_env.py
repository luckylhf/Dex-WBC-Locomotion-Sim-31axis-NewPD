"""Check the real-robot installation without creating a ROS node."""

import argparse
from inspect import signature
import os
from pathlib import Path
import platform
import sys

from .head_mode import add_head_argument, check_head_position
from .torque_scale import add_torque_scale_argument, torque_scales


def check_environment(driver_root, config_path, ct_scale_profile='sdk', fixed_head_position=None):
    platform_info = platform.system(), platform.machine(), sys.implementation.name, sys.version_info[:2]
    if platform_info != ('Linux', 'x86_64', 'cpython', (3, 12)):
        raise ValueError('Use the real-robot x86_64 Linux CPython 3.12 environment')
    if os.environ.get('ROS_DISTRO') != 'jazzy':
        raise ValueError('Source the ROS 2 Jazzy environment and the robot message workspace')

    deploy = driver_root.resolve() / 'Deploy_Tienkung'
    config_path = config_path or deploy / 'config/dex_config_real.yaml'
    if not (deploy / 'common/robot_interface.py').is_file() or not config_path.is_file():
        raise ValueError('Provide the Dex-RL 31-axis driver root and its real-robot configuration')

    import mujoco
    import yaml
    from bodyctrl_msgs.msg import CmdMotorCtrl, Imu, MotorCtrl, MotorStatusMsg
    from geometry_msgs.msg import Twist
    from rclpy.type_support import check_for_type_support
    from sensor_msgs.msg import Joy
    from sptlib_python import funcSPTrans

    from gait import contract
    from real_wbc.node import _check_config, _check_layout, _configure_states
    from tools.verify_model import verify

    if mujoco.__version__ != contract['mujoco_version']:
        raise ValueError(f"Install MuJoCo {contract['mujoco_version']} in the real-robot environment")
    for message in (CmdMotorCtrl, Imu, MotorCtrl, MotorStatusMsg, Twist, Joy):
        check_for_type_support(message)
    funcSPTrans()

    sys.path.insert(1, str(deploy))
    from common.body_id_map import BodyServoIdMap
    from common.joystick import JoystickHumanoid
    from common.robot_data import RobotData
    from common.robot_interface import RobotInterfaceImpl
    from policy.stop.fsm_stop import FSMStateStop
    from policy.zero.fsm_zero import FSMStateZero

    if ('walk_button' not in signature(JoystickHumanoid).parameters
            or 'publish_commands' not in signature(RobotInterfaceImpl.init).parameters):
        raise ValueError('The 31-axis driver lacks the NewPD walk-button or shadow-mode interface')
    config = yaml.safe_load(config_path.read_text())
    _check_config(config, contract)
    fixed_head_position = check_head_position(fixed_head_position, contract)
    if fixed_head_position is not None and 'fixed_head_position' not in signature(RobotInterfaceImpl).parameters:
        raise ValueError('The selected driver does not support --disable-head. Use the bundled Dex-RL-31axis.')
    mapping = BodyServoIdMap()
    mapping.body_can_id_map_init()
    joints = contract['joint_names']
    _check_layout(joints, mapping)
    torque_scales(ct_scale_profile, joints)
    data = RobotData(len(joints), len(joints) + 6)
    data.config_file_ = str(config_path)
    _configure_states(FSMStateStop(data), FSMStateZero(data), contract, fixed_head_position)
    verify()
    print(f'Real-robot Python, ROS message types, SPT import, driver layout and model verified '
          f'with torque scale profile: {ct_scale_profile}.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dex-rl-root', required=True, type=Path, help='Driver root containing Deploy_Tienkung')
    parser.add_argument('--config', type=Path, help='Real-robot configuration file')
    add_torque_scale_argument(parser)
    add_head_argument(parser)
    args = parser.parse_args(argv)
    try:
        check_environment(args.dex_rl_root, args.config, args.ct_scale_profile, args.disable_head)
    except (AttributeError, ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
        parser.exit(1, f'Preflight failed: {error}\n')


if __name__ == '__main__':
    main()
