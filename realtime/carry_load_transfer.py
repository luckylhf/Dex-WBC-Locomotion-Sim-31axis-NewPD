"""Stand, transfer wrist-end payload, then hold or walk and park."""
import json
from pathlib import Path

import mujoco
import numpy as np

from gait import dt
from .carry_model import ARM_ORDER, SIDES
from .omni_preview import yaw_rot
from .carry_omni import CarryOmniPreview
from .carry_payload import CarryPayloadPreview
from .wrench_lean import WrenchLean


class PayloadSupport:
    """Test fixture. Only the physics side receives the applied load and its schedule."""

    def __init__(self, plant, added_mass, start, ramp):
        self.m, self.d, self.box = plant.model, plant.data, plant.box_id
        self.grips = [self.m.site(f'carry/box_{side}').id for side in SIDES]
        self.force = -.5 * added_mass * self.m.opt.gravity
        self.zero = np.zeros(3)
        self.start, self.end = start, start + ramp
        self.ramp = ramp

    def apply(self):
        d = self.d
        d.qfrc_applied.fill(0.)
        if d.time >= self.end:
            return
        phase = np.clip((d.time - self.start) / self.ramp, 0., 1.)
        support = self.force * (1. - phase**2 * (3. - 2. * phase))
        for grip in self.grips:
            mujoco.mj_applyFT(self.m, d, support, self.zero, d.site_xpos[grip],
                              self.box, d.qfrc_applied)

    def metadata(self):
        return dict(start_s=self.start, fully_transferred_s=self.end,
                    initial_upward_force_per_grip_n=float(self.force[2]),
                    method='Smooth withdrawal of separate vertical support at both added-mass centres')


class BracedStanding(WrenchLean):
    """Use measured support for arm torque and the same wrench for waist and leg balance."""

    def __init__(self, plant, sensors, preview, *, lean_gain, com_gain, force_tau,
                 arm_damping_scale, waist_damping_scale):
        super().__init__(plant, sensors, lean_gain, 16., preview, com_gain, True)
        self.waist_neutral = self.d.qpos[self.qadr]
        m = plant.model
        arm_actuators = plant.aids[ARM_ORDER]
        self.arm_force_limits = np.moveaxis(m.actuator_forcerange[arm_actuators], -1, 0)
        self.arm_control_limits = np.moveaxis(m.actuator_ctrlrange[arm_actuators], -1, 0)
        # Retain posture stiffness and force limits. The servo applies the higher
        # velocity damping on each physics substep while holding the load.
        m.actuator_biasprm[arm_actuators, 2] *= arm_damping_scale
        m.actuator_biasprm[plant.aids[self.index], 2] *= waist_damping_scale
        self.smoothing = 1. - np.exp(-dt / force_tau)

    def grip_engaged(self, gpos, grot):
        # The wide-angle transient in the grip does not erase a valid load signal
        # while both welds remain engaged and neither grip has pulled away.
        return np.max(gpos) < .025

    def waist_target(self, measured):
        return self.waist_neutral + self.target_pitch - self.filtered / self.kp

    def arm_targets(self, holder, mass):
        m, data = holder.m, holder.data
        data.qpos[:] = holder.d.qpos
        mujoco.mj_fwdPosition(m, data)
        mujoco.mj_rne(m, data, 0, holder.bias)
        gravity = holder.bias[holder.va]
        support = np.empty_like(gravity)
        for side, site in enumerate(holder.grip):
            mujoco.mj_jacSite(m, data, holder.jac, None, site)
            support[side] = holder.jac[2, holder.va[side]] * .5 * self.g * mass
        base = holder.arm + np.clip(gravity, *self.arm_force_limits) / holder.kp
        loaded = holder.arm + np.clip(gravity + support, *self.arm_force_limits) / holder.kp
        actual = np.clip(loaded, *self.arm_control_limits)
        return actual, actual - np.clip(base, *self.arm_control_limits)


class BracedCarryPreview(CarryPayloadPreview):
    def hold(self, b, n):
        stand = self.profile.get('stand')
        if b.kind != 'gather' or not stand:
            return super().hold(b, n)
        center = b.feet[:, :2].mean(axis=0) + yaw_rot(b.yaw)[:2, :2] @ [stand['x_cop'], 0.]
        self.add('stand', min(n, 65), b.side, b.feet, center,
                 self.ik.neutral_height-stand['crouch'], b.path_xy, 0.,
                 yaw=b.yaw, foot_yaw=self.feet_angles(b))

    def park_center(self, feet, yaw, cfg, cmd):
        center = super().park_center(feet, yaw, cfg, cmd)
        offsets = self.values(cmd, 'park_center')
        return center + yaw_rot(yaw)[:2, :2] @ [offsets.get('x', 0.), offsets.get('y', 0.)]

    def park_trim(self, cmd, side, cfg):
        # Use the calibrated parking profile. The legacy trim extrapolated a
        # linear correction from 1 kg, which overshot the gather at high loads.
        return CarryOmniPreview.park_trim(self, cmd, side, cfg)


def load_profile(directory):
    profile = json.loads((directory / 'carry_omni_calibration.json').read_text())
    for name in ('carry_loaded_forward_calibration.json', 'carry_loaded_omni_calibration.json'):
        for section, entries in json.loads((directory / name).read_text()).items():
            profile.setdefault(section, {}).update(entries)
    return profile
