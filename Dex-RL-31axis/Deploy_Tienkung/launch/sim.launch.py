"""Direct users of the legacy simulation launcher to NewPD."""


def generate_launch_description():
    raise RuntimeError(
        'The standalone Dex-RL simulator requires the original 29-axis deployment. '
        'From the NewPD root, run ./run.sh keyboard or '
        './ros_sim/run.sh --viewer --out out/ros-01 (run ./ros_sim/run.sh build first).'
    )
