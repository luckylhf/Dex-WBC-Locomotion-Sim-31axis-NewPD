"""Smoke-test manual standby, first keypress and reset on the real keyboard controller."""
import json
from tempfile import TemporaryDirectory

import numpy as np

from gait import contract, root
from realtime.hand_viewer import Session, argument_parser
from realtime.omni_preview import OmniPreview


def check(legacy):
    scratch = root / '.work/tmp'
    scratch.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=scratch) as directory:
        args = argument_parser().parse_args(['--headless', '--out', directory] + (['--legacy-stand'] if legacy else []))
        session = Session(args)
        if legacy:
            from reference_54k.keyboard import KeyboardPreview, STANDING_POSE
            assert type(session.preview) is KeyboardPreview
            old_q = json.loads(STANDING_POSE.read_text())
            expected = np.array([old_q[name] for name in contract['joint_names']], dtype=np.float32)
        else:
            assert type(session.preview) is OmniPreview
            expected = session.preview.joints[0].copy()
        for cycle in range(2):
            np.testing.assert_array_equal(session.data.qpos[session.plant.qadr], expected)
            np.testing.assert_array_equal(session.controller.q0, np.float32(contract['default_q']))
            for _ in range(100):
                session.poll_input()
                session.tick()
            assert session.command_log == [] and set(session.stages) == {'stand'}
            if legacy:
                np.testing.assert_array_equal(session.preview.joints[-1], expected)
            else:
                # Native standing continues solving foot IK while the policy balances.
                xy = np.asarray(session.poses)[:, :2]
                assert np.linalg.norm(xy[-1] - xy[0]) < .025 and not session.failed
            if cycle == 0:
                session.teleop.key_callback(session.teleop.glfw.KEY_W)
                session.poll_input()
                for _ in range(150):
                    session.tick()
                assert 'walk' in session.stages and not session.failed
                session.teleop.key_callback(session.teleop.glfw.KEY_R)
                session.poll_input()


def main():
    for legacy in (False, True):
        check(legacy)
    print('Native and legacy keyboard stance, W, and R verified')


if __name__ == '__main__':
    main()
