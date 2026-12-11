"""Dex-RL motor I/O, ZERO state and online Dex 31-axis WBC."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import mujoco
import numpy as np

from dex_mimic.deployment.dex_rl_ankle import DexRLAnkleTransmission, JointCommand, JointState
from dex_mimic.deployment.runtime import quat_to_mat
from gait import contract
from tools.compile_model import ensure_model
from realtime.omni_preview import ZERO, OmniPreview, yaw_rot
from realtime.sim import CALIBRATION, initial_controller
from .head_mode import head_indices


HANDOFF_TICKS = 30  # 0.3 s at 100 Hz, with both endpoints included.
ZERO_SETTLE_SECONDS = .20
ZERO_FEEDBACK_MAX_AGE = .10
ZERO_POSITION_TOLERANCE = .10  # rad
ZERO_VELOCITY_TOLERANCE = .20  # rad/s
PREVIEW_TRIM_FRAME = 400
FEEDBACK_GROUPS = ('leg', 'waist', 'head', 'arm', 'imu')


class WalkingPolicy:
    """50 Hz footstep references and frozen Dex 31-axis inference."""

    def __init__(self, *, fixed_head_position=None):
        root = Path(__file__).resolve().parents[1]
        ensure_model()
        if mujoco.__version__ != contract['mujoco_version']:
            raise ValueError('Expected the frozen 100K model and its MuJoCo version')
        self.calibration = json.loads(CALIBRATION.read_text())
        self.options = json.loads((root / 'realtime/omni_calibration.json').read_text())
        self.preview = OmniPreview(self.calibration, self.options)
        with TemporaryDirectory(prefix='dex-wbc-real-') as directory:
            self.controller = initial_controller(self.preview, Path(directory))
        if self.controller.root_feedback:
            raise ValueError('This hardware entry requires a proprioceptive WBC policy')
        self.kp = np.array(contract['kp'], dtype=float)
        self.kd = np.array(contract['kd'], dtype=float)
        self.on_inference_error = None
        self.fixed_head_joints = None
        if fixed_head_position is not None:
            indices = head_indices(contract)
            self.fixed_head_joints = (indices, fixed_head_position)
            fixed_offset = np.asarray(fixed_head_position) - self.controller.q0[indices]
            self.fixed_head_action = fixed_offset / self.controller.alpha[indices]

    def enter(self, quaternion):
        rotation = quat_to_mat(quaternion)
        self.heading = np.arctan2(rotation[1, 0], rotation[0, 0])
        self.preview = OmniPreview(self.calibration, self.options, model=self.preview.ik.model)
        self.frame = 0
        self.controller.reset()
        if self.fixed_head_joints is not None:
            indices, _ = self.fixed_head_joints
            self.controller.previous_action[indices] = self.fixed_head_action

    def step(self, state, quaternion, gyro, walk_command):
        preview = self.preview
        frame = self.frame
        if frame >= PREVIEW_TRIM_FRAME:
            frame = preview.trim_history(frame)
        preview.command(frame, walk_command)
        ctl = self.controller
        # The planner owns the clock. Inference reuses one writable reference slot.
        ctl.frame = 0
        ctl.reference['goal'][0] = preview.goal(frame, fixed_joints=self.fixed_head_joints)
        ctl.reference['root_R'][0] = yaw_rot(self.heading + preview.angles[frame])
        target = ctl.step(state.position, state.velocity, quaternion, gyro,
                          on_inference_error=self.on_inference_error)
        if self.fixed_head_joints is not None:
            indices, position = self.fixed_head_joints
            target[indices] = position
            ctl.previous_action[indices] = self.fixed_head_action
        self.frame = frame + 1
        return target  # The 100K controller applies its joint limits and records the clipped action.


class HardwareCycle:
    """100 Hz Dex-RL motor cycle. Only alternate ticks update the WBC target."""

    def __init__(self, interface, stop, zero, policy, states, *, publish=False,
                 reference=False, fixed_head_position=None):
        if not interface.initialized or interface.sim is not False or interface.fun_s2p is None:
            raise ValueError('HardwareCycle requires an initialized Dex-RL real interface and ankle solver')
        self.interface = interface
        self.data = interface.robot_data_
        self.stop_state = stop
        self.zero = zero
        self.policy = policy
        self.states = states
        self.publish = publish
        self.reference = reference
        self.phase = states.STOP
        self._stop_holding = False
        self._damping = False
        self._last_serial_command = None
        self._zero_stable_since = None
        self.transmission = DexRLAnkleTransmission(contract['joint_names'], solver=interface.fun_s2p)
        self.zeros = np.zeros(len(contract['joint_names']))
        self.tail = slice(interface.floating_base_dof, None)
        self.feedback_groups = FEEDBACK_GROUPS
        self.active_joints = slice(None)
        if fixed_head_position is not None:
            self.feedback_groups = tuple(group for group in FEEDBACK_GROUPS if group != 'head')
            self.active_joints = np.ones(len(contract['joint_names']), dtype=bool)
            self.active_joints[head_indices(contract)] = False

    @property
    def walk_ready(self):
        return self.phase == self.states.WALKAMP and self._walk_armed and self.tick >= HANDOFF_TICKS

    @property
    def is_damping(self):
        return self._damping

    def step(self, flag, time_passed, *, wbc_requested=False, walk_command=ZERO):
        io, data, tail = self.interface, self.data, self.tail
        io.update_sensor_states()
        io.update_robot_state()
        if (not self.reference and 'head' in self.feedback_groups
                and time.monotonic() - io.last_received.get('head', -np.inf) > io.feedback_timeout):
            raise TimeoutError('31-axis head motor feedback missing or stale')
        data.time_now_ = time_passed
        feedback = JointState(*(values[tail].copy() for values in (data.q_a_, data.q_dot_a_, data.tau_a_)))
        if not self.reference and not flag.enable:
            flag.fsm_state_command = 'gotoSTOP'
            return self.damping_stop(flag, feedback.position)
        if self._damping and flag.fsm_state_command != 'gotoZERO':
            return self.damping_stop(flag, feedback.position)
        if self._damping and not self._feedback_fresh_for_zero():
            raise TimeoutError('Fresh motor and IMU feedback is required to re-enter ZERO')
        self._damping = False
        serial_command = None

        def joint_control(state):
            nonlocal serial_command
            command = self._joint_command(state, flag, wbc_requested, walk_command)
            serial_command = JointCommand(*(value.copy() for value in command))
            return serial_command

        command = self.transmission.control_cycle(feedback, joint_control, check_success=not self.reference)
        result = self._send(command, flag)
        self._last_serial_command = serial_command
        return result

    def _feedback_fresh_for_zero(self):
        # Reference feedback waits for the first packet from each active group in the driver.
        # The 0.10 s readiness and rearm check is part of the NewPD damping path.
        if self.reference:
            return True
        now = time.monotonic()
        return all(now - self.interface.last_received.get(group, -np.inf) <= ZERO_FEEDBACK_MAX_AGE
                   for group in self.feedback_groups)

    def _zero_ready(self, state):
        last = self._last_serial_command
        active = self.active_joints
        if (not self._feedback_fresh_for_zero() or last is None or self.zero.q_factor_ < self.zero.interp_max_
                or np.max(np.abs(last.position[active] - state.position[active])) > ZERO_POSITION_TOLERANCE
                or np.max(np.abs(state.velocity[active])) > ZERO_VELOCITY_TOLERANCE):
            self._zero_stable_since = None
            return False
        elapsed = self.data.time_now_
        if self._zero_stable_since is None:
            self._zero_stable_since = elapsed
        return elapsed - self._zero_stable_since >= ZERO_SETTLE_SECONDS

    def _transition(self, flag, state, wbc_requested):
        zero_ready = self.phase == self.states.ZERO and self._zero_ready(state)
        if flag.fsm_state_command == 'gotoSTOP':
            phase = self.states.STOP
        elif flag.fsm_state_command == 'gotoZERO':
            phase = self.states.ZERO
        elif flag.fsm_state_command == 'gotoWALKAMP' and wbc_requested and zero_ready:
            # WALKAMP is only the Dex-RL driver's publication allowlist entry.
            phase = self.states.WALKAMP
        else:
            return
        if phase == self.phase:
            return
        self._exit_phase()
        self.phase = phase
        if phase == self.states.ZERO:
            self.zero.on_enter()
            self._zero_stable_since = None
        elif phase == self.states.WALKAMP:
            self.tick = 0
            self._handoff_origin = self._last_serial_command
            self._walk_armed = False

    def _exit_phase(self):
        if self.phase == self.states.ZERO:
            self.zero.on_exit()
        elif self._stop_holding:
            self.stop_state.on_exit()
            self._stop_holding = False

    def _joint_command(self, state, flag, wbc_requested, walk_command):
        data, tail = self.data, self.tail
        data.q_a_[tail], data.q_dot_a_[tail], data.tau_a_[tail] = state
        self._transition(flag, state, wbc_requested)
        if self.phase != self.states.WALKAMP:
            if self.phase == self.states.STOP and not self._stop_holding:
                # Both fault modes share NewPD's STOP pose latch and contract gains.
                # The measured pose is in serial coordinates after the ankle conversion.
                self.stop_state.on_enter()
                self._stop_holding = True
            controller = self.stop_state if self.phase == self.states.STOP else self.zero
            controller.run(flag)
            kp, kd = ((self.policy.kp, self.policy.kd) if self.phase == self.states.ZERO
                      else (data.joint_kp_p_, data.joint_kd_p_))
            command = JointCommand(data.q_d_[tail], data.q_dot_d_[tail], data.tau_d_[tail],
                                   kp, kd)
        else:
            quaternion = data.get_robot_quat()
            if self.tick == 0:
                self.policy.enter(quaternion)
            if walk_command == ZERO:
                self._walk_armed = True
            if self.tick % 2 == 0:
                velocity = walk_command if self.walk_ready else None
                self.target = self.policy.step(state, quaternion, data.get_angular_velocity(), velocity or ZERO)
            target = JointCommand(self.target, self.zeros, self.zeros, self.policy.kp, self.policy.kd)
            command = self._handoff_command(target)
            self.tick += 1
        data.q_d_s_[tail] = command.position
        return command

    def _handoff_command(self, target):
        start = self._handoff_origin
        if self.tick == 0:
            return start
        if self.tick >= HANDOFF_TICKS:
            return target
        progress = self.tick / HANDOFF_TICKS
        blend = progress**2 * (3. - 2. * progress)
        # ZERO and standing WBC share gains, so only the position target is blended.
        position = (1. - blend) * start.position + blend * target.position
        return JointCommand(position, self.zeros, self.zeros, target.kp, target.kd)

    def enter_damping(self):
        self._exit_phase()
        self.phase = self.states.STOP
        self._damping = True
        self._last_serial_command = None

    def damping_stop(self, flag, position=None):
        self.enter_damping()
        position = self.zeros if position is None else position
        # Damping-only stop matches Dex-RL's fault path and bypasses the position-PD conversion.
        return self._send(JointCommand(position, self.zeros, self.zeros, self.zeros, np.ones_like(self.zeros)), flag)

    def _send(self, command, flag):
        io, data, tail = self.interface, self.data, self.tail
        data.q_d_[tail], data.q_dot_d_[tail], data.tau_d_[tail] = command[:3]
        data.joint_kp_p_[:], data.joint_kd_p_[:] = command[3:]
        io.update_param(current_state=self.phase)
        io.convert_to_motor_commands()
        if self.publish:
            io.publish_motor_commands(flag)
        return command
