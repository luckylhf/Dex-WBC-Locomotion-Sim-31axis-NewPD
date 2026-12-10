#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$root"
export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}" PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1

if [[ "${1:-}" != --help && "${1:-}" != -h ]]; then
    if [[ "${ROS_DISTRO:-}" != jazzy ]]; then
        source /opt/ros/jazzy/setup.bash
    fi
    if [[ -n "${DEX_WBC_XOS_SETUP:-}" ]]; then
        source "$DEX_WBC_XOS_SETUP"
    elif ! (ros2 pkg prefix body_control && ros2 pkg prefix joystick) >/dev/null 2>&1; then
        if [[ -r /home/ubuntu/xos/install/setup.bash ]]; then
            source /home/ubuntu/xos/install/setup.bash
        elif [[ -r /home/ubuntu/xos/setup.bash ]]; then
            source /home/ubuntu/xos/setup.bash
        fi
    fi
fi

real_python="${DEX_WBC_REAL_PYTHON:-/home/ubuntu/wbc_venv/bin/python}"
if [[ -z "${DEX_WBC_REAL_PYTHON:-}" && ! -x "$real_python" ]]; then
    real_python=python3
fi
exec "$real_python" -m real_wbc.bringup "$@"
