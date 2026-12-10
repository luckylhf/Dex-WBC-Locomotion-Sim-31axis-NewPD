"""Velocity detents shared by the real and simulated Dex joysticks."""

import math

STICK_DEADZONE = .05
MOVE_STEP = .05  # m/s
YAW_STEP = .05  # rad/s
VELOCITY_STEPS = (MOVE_STEP, MOVE_STEP, YAW_STEP)
VELOCITY_LIMITS = ((-.30, .40), (-.30, .30), (-.45, .45))


def stick_speed(stick, speed, limits, step):
    """Snap a calibrated stick speed to the nearest step inside its limits."""
    if abs(stick) <= STICK_DEADZONE:
        return 0.
    maximum = limits[1] if speed >= 0. else -limits[0]
    max_level = math.floor(round(maximum / step, 12))
    level = min(max_level, math.floor(abs(speed) / step + .5))
    return math.copysign(round(level * step, 2), speed) if level else 0.
