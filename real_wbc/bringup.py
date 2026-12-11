"""Start the NewPD hardware launch or use already-running XOS nodes."""

import os
from pathlib import Path
import sys

from .node import argument_parser, main as run_controller


def main(argv=None):
    root = Path(__file__).resolve().parents[1]
    parser = argument_parser(root / 'Dex-RL-31axis')
    parser.description = __doc__
    parser.add_argument('--controller-only', action='store_true', help='Use already-running body_control and joystick')
    args = parser.parse_args(argv)
    config = args.config or os.environ.get('ROBOT_CONFIG')
    driver_root = str(args.dex_rl_root.resolve())
    config_path = str(Path(config).resolve()) if config else ''

    if args.controller_only:
        controller_args = ['--dex-rl-root', driver_root, '--walk-button', args.walk_button,
                           '--ct-scale-profile', args.ct_scale_profile, '--joy-loss-mode', args.joy_loss_mode]
        if config_path:
            controller_args += ['--config', config_path]
        if args.publish:
            controller_args.append('--publish')
        return run_controller(controller_args)

    from launch import LaunchDescription, LaunchService
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource

    launch_file = root / 'Dex-RL-31axis/Deploy_Tienkung/launch/real.launch.py'
    launch_arguments = {
        'newpd_root': str(root),
        'real_python': sys.executable,
        'dex_rl_root': driver_root,
        'config': config_path,
        'ct_scale_profile': args.ct_scale_profile,
        'walk_button': args.walk_button,
        'joy_loss_mode': args.joy_loss_mode,
        'publish': str(args.publish).lower(),
    }
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file)),
                                 launch_arguments=launch_arguments.items()),
    ]))
    return service.run()


if __name__ == '__main__':
    sys.exit(main())
