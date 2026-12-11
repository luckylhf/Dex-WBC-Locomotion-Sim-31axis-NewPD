"""Fixed head coordinates for a test with head motor I/O disabled."""

import math

HEAD_JOINTS = ('head_yaw_joint', 'head_pitch_joint')
HEAD_COMMAND_TOPIC = '/head/cmd_ctrl'


def head_indices(contract):
    return [contract['joint_names'].index(name) for name in HEAD_JOINTS]


def add_head_argument(parser):
    parser.add_argument('--disable-head', type=float, nargs=2, metavar=('YAW_RAD', 'PITCH_RAD'),
                        help='Skip head motor I/O and use the two measured fixed joint angles in the policy')


def check_head_position(angles, contract):
    if angles is None:
        return None
    if len(angles) != len(HEAD_JOINTS):
        raise ValueError('Provide fixed head yaw and pitch in radians')
    for name, angle in zip(HEAD_JOINTS, angles):
        limits = contract['head_limits'][name]
        if not math.isfinite(angle) or not limits['lower'] <= angle <= limits['upper']:
            raise ValueError(f'Fixed {name} must be within the policy limits in radians')
    return tuple(angles)
