"""Dex-RL Joy mapping, valid slider speeds and interactive D/A start gate."""
import math

from dex_mimic.deployment.joystick import VELOCITY_LIMITS, VELOCITY_STEPS, stick_speed

ZERO = (0., 0., 0.)


def valid_joy(axes):
    return len(axes) >= 12 and all(math.isfinite(x) for x in axes[:12])


def velocity(axes):
    if not valid_joy(axes):
        return ZERO
    if axes[10] > .5 or axes[7] < -.5:
        return ZERO
    # Decode each Dex-RL motion axis independently. Positive vx is forward,
    # positive vy is left and positive yaw is a left turn. Y2 is unused.
    sticks = (axes[2], -axes[3], -axes[0])
    result = []
    for raw_stick, limits, step in zip(sticks, VELOCITY_LIMITS, VELOCITY_STEPS):
        stick = min(1., max(-1., raw_stick))
        scale = limits[1] if stick >= 0. else -limits[0]
        result.append(stick_speed(stick, stick * scale, limits, step))
    return tuple(result)


AXES = ('y1', 'x1', 'turn')


def speed_levels(axis):
    """The GUI fills each axis only with speeds the controller can request."""
    lower, upper = VELOCITY_LIMITS[axis]
    step = VELOCITY_STEPS[axis]
    first, last = round(lower / step), round(upper / step)
    return tuple(round(level * step, 2) for level in range(first, last + 1))


def speed_to_stick(axis, speed):
    lower, upper = VELOCITY_LIMITS[axis]
    limit = upper if speed >= 0. else -lower
    return speed / limit if axis == 0 else -speed / limit


class StartGate:
    """Arm motion only after D, release D, then a new press of A."""

    def __init__(self):
        self.prepared = False
        self.armed = False
        self.a_pressed = False
        self.d_pressed = False
        self.prepare_requests = 0
        self.stopped = False

    def update(self, axes):
        if not valid_joy(axes):
            return ZERO
        a_pressed = axes[8] > .5
        d_pressed = axes[11] > .5
        if axes[10] > .5:
            self.stopped = True
            self.prepared = self.armed = False
        elif d_pressed:
            self.armed = False
            if not a_pressed and (not self.stopped or not self.d_pressed):
                self.stopped = False
                if not self.prepared or not self.d_pressed:
                    self.prepare_requests += 1
                self.prepared = True
        elif a_pressed and not self.a_pressed and self.prepared and axes[7] >= -.5:
            self.armed = True
            self.prepared = False
        self.a_pressed = a_pressed
        self.d_pressed = d_pressed
        return velocity(axes) if self.armed else ZERO
