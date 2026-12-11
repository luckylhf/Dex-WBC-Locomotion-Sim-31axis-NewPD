"""
Robot Interface
Python equivalent of the C++ RobotInterface class
"""
from __future__ import annotations
from queue import Empty
from threading import Lock
import yaml
import os
from abc import ABC, abstractmethod
from typing import Dict, Any

import numpy as np
# ROS messages
from bodyctrl_msgs.msg import MotorStatusMsg, CmdMotorCtrl, MotorCtrl, Imu, MotorStatus
import rclpy
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import transforms3d as t3d
from .body_id_map import BodyServoIdMap
from .robot_data import RobotData
import functools
import time
import math

from common.joystick import ControlFlag
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64
from FSM.fsm_base import FSMStateName

def timing_decorator(func):
    """
    装饰器：记录函数执行时间
    """
    @functools.wraps(func)
    def wrapper(*args, **kwargs):
        start_time = time.perf_counter()
        result = func(*args, **kwargs)
        end_time = time.perf_counter()
        execution_time = end_time - start_time
        # print(f"[TIMING] {func.__name__} executed in {execution_time:.6f} seconds")
        return result
    return wrapper


class RobotInterface(ABC):
    """机器人接口抽象基类"""

    def __init__(self, robot_data: RobotData):
        self.robot_data_ = robot_data

    @abstractmethod
    def init(self, node: Node, *, publish_commands: bool = True):
        """初始化接口"""
        pass

    @abstractmethod
    def update_robot_data(self, flag:ControlFlag, time_passed: float):
        """更新机器人状态"""
        pass


    @abstractmethod
    def send_motor_commands(self, flag: ControlFlag):
        """发布电机控制命令"""
        pass



class RobotInterfaceImpl(RobotInterface):
    """机器人接口具体实现"""

    # 国创兼容由 NewPD 在接口实例上显式开启。
    reference_feedback = False

    def __init__(self, robot_data: RobotData, config_path: str = '', sim=None, *, fixed_head_position=None):
        super().__init__(robot_data)
        self.initialized = False
        self.node = None
        self.config_path = config_path
        self.sim_override = sim
        self.last_received = {}
        self.feedback_timeout = 0.5
        self._feedback_lock = Lock()
        self._feedback = {}
        self._motor_feedback_received = False
        self.publish_commands = True

        # ID映射
        self.id_map = BodyServoIdMap()
        self.id_map.body_can_id_map_init()
        self._fixed_head_position = None
        if fixed_head_position is not None:
            self._fixed_head_position = np.array(fixed_head_position, dtype=float)
            if (self._fixed_head_position.shape != (2,)
                    or not np.isfinite(self._fixed_head_position).all()):
                raise ValueError('Expected two finite fixed head joint angles')

        self._motor_ids_by_group = {}
        self._isolated_motor_ids = set()
        start = 0
        for group in ('leg', 'waist', 'head', 'arm'):
            count = getattr(self.id_map, f'{group}_motor_nums')
            motor_ids = {self.id_map.get_id_by_index(i) for i in range(start, start + count)}
            if group == 'head' and self._fixed_head_position is not None:
                self._head_slice = slice(start, start + count)
                self._isolated_motor_ids = motor_ids
            else:
                self._motor_ids_by_group[group] = motor_ids
            start += count


        # 关节维度
        self.floating_base_dof = 6
        self.whole_joint_nums = self.id_map.whole_motor_nums + self.floating_base_dof

        # 临时变量用于优化计算
        self.temp_q = np.empty(self.id_map.whole_motor_nums)
        self._temp_zero_cnt = np.empty(self.id_map.whole_motor_nums)

        # 电机控制参数
        self.motor_dir = np.ones(self.id_map.whole_motor_nums)
        self.zero_cnt = np.zeros(self.id_map.whole_motor_nums)
        self.zero_offset = np.zeros(self.id_map.whole_motor_nums)

        # 关节限位
        self.joint_limits = {}
        self.joint_pos_threshold = math.pi

        # 串并联转换器
        self.fun_s2p = None

        # 串并联转换相关变量
        self.left_ankle_indices = np.array([4, 5]) + self.floating_base_dof
        self.right_ankle_indices = np.array([10, 11]) + self.floating_base_dof
        self.q_a_p = np.zeros(4)  # 并联关节位置
        self.qdot_a_p = np.zeros(4)  # 并联关节速度
        self.tor_a_p = np.zeros(4)  # 并联关节力矩
        self.ankle_kp_p = np.zeros(4)  # 并联关节刚度
        self.ankle_kd_p = np.zeros(4)  # 并联关节阻尼

        # TF相关属性
        self.tf_buffer = None
        self.tf_listener = None
        
        # ROS publishers and subscribers
        self.pub_leg_motor_cmd = None
        self.pub_arm_motor_cmd = None
        self.pub_waist_motor_cmd = None
        self.pub_head_motor_cmd = None
        self.sub_leg_state = None
        self.sub_arm_state = None
        self.sub_waist_state = None
        self.sub_head_state = None

        # 当前机器人所处状态
        self.current_state: FSMStateName = FSMStateName.STOP

    def update_param(self, current_state: FSMStateName = None):
        """更新机器人接口"""
        if current_state is not None:
            self.current_state = current_state

    def load_config(self):
        """从配置文件加载关键参数"""
        config_path = self.config_path
        if not os.path.exists(config_path):
            self.node.get_logger().error(
                f"Joint limits config file not found: {config_path}")
            raise FileNotFoundError(
                f"Joint limits config file not found: {config_path}")

        try:
            with open(config_path, 'r') as f:
                config = yaml.safe_load(f)
        except Exception as e:
            self.node.get_logger().error(
                f"Failed to load joint limits config from {config_path}: {e}")
            raise RuntimeError(
                f"Failed to load joint limits config from {config_path}: {e}")

        # 读取运行模式
        self.sim = config.get('sim') if self.sim_override is None else self.sim_override
        if not self.sim and self.fun_s2p is None:
            from sptlib_python import funcSPTrans
            self.fun_s2p = funcSPTrans()
        self.debug = config.get('debug')
        # 机器人接口配置
        interface_config = config.get('robot_interface')
        # 是否限位
        self.clip_actions = interface_config.get('clip_actions')
        # 加载关节限位值
        self._load_joint_limits(interface_config)
        # 加载控制状态
        self._load_control_status(interface_config)
        self.zero_pos = np.asarray(interface_config.get('zero_pos'), dtype=float)
        self.ct_scale = np.asarray(interface_config.get('ct_scale'), dtype=float)
        for name, values in (('zero_pos', self.zero_pos), ('ct_scale', self.ct_scale)):
            if values.shape != (self.id_map.whole_motor_nums,) or not np.isfinite(values).all():
                raise ValueError(f'{name} must contain {self.id_map.whole_motor_nums} finite values')
        # IMU 数据偏移
        self.xsense_roll_offset = float(interface_config.get('xsense_data_roll_offset', 0.0))
        if not math.isfinite(self.xsense_roll_offset):
            raise ValueError('xsense_data_roll_offset must be finite')
        # 禁用电机
        self.disable_joints_ = interface_config.get('disable_joints', False)
        # 脚踝Kp,Kd
        self.ankle_kp_p = np.array(interface_config.get('ankle_kp_p'))
        self.ankle_kd_p = np.array(interface_config.get('ankle_kd_p'))

    def _load_control_status(self, config: Dict[str, Any]):
        # 字符串命令到枚举值的映射
        state_to_FSMState = {
            "STOP": FSMStateName.STOP,
            "ZERO": FSMStateName.ZERO,
            "WALKAMP": FSMStateName.WALKAMP,
            "BEYONDZERO": FSMStateName.BEYONDZERO,
            "BEYONDMIMIC": FSMStateName.BEYONDMIMIC,
            "MIMIC": FSMStateName.MIMIC,
            "MIMICDEFAULT": FSMStateName.MIMICDEFAULT,
        }
        self.waist_control_status = [state_to_FSMState[state] for state in config.get('waist_control_status')]
        self.legs_control_status = [state_to_FSMState[state] for state in config.get('legs_control_status')]
        self.arms_control_status = [state_to_FSMState[state] for state in config.get('arms_control_status')]
        self.head_control_status = [state_to_FSMState[state] for state in config.get('head_control_status', [])]
        self.left_arm_only_status = [state_to_FSMState[state] for state in config.get('left_arm_only_status')]
        self.right_arm_only_status = [state_to_FSMState[state] for state in config.get('right_arm_only_status')]

    def _load_joint_limits(self, config: Dict[str, Any]):
        """从配置文件加载关节限位值"""
        # 从配置中获取关节限位信息
        joint_limits_config = config.get('joint_limits', None)

        if joint_limits_config is None:
            error_msg = "No joint_limits section in config"
            self.node.get_logger().error(error_msg)
            raise ValueError(error_msg)
        else:
            # 从配置中加载限位值
            for joint_name, limits in joint_limits_config.items():
                if 'min' in limits and 'max' in limits:
                    self.joint_limits[joint_name] = {
                        'min': float(limits['min']),
                        'max': float(limits['max'])
                    }
                else:
                    error_msg = f"Invalid limits for joint {joint_name}"
                    self.node.get_logger().error(error_msg)
                    raise ValueError(error_msg)

            self.node.get_logger().info(f"Loaded joint limits from {config}")
        # 预计算ID到限位的映射
        self.id_to_limits = {}
        for joint_name, limits in self.joint_limits.items():
            index = self.id_map.get_index_by_name(joint_name)
            if index >= 0:
                motor_id = self.id_map.get_id_by_index(index)
                self.id_to_limits[motor_id] = limits

        # 记录加载的限位值
        for joint_name, limits in self.joint_limits.items():
            self.node.get_logger().debug(
                f"Joint {joint_name}: [{limits['min']}, {limits['max']}]")
        print("-" * 30 + '关节限位值' + '-' * 30)
        print(self.joint_limits)

    def init(self, node: Node, *, publish_commands: bool = True):
        """Initialize feedback subscriptions and optionally create command publishers."""
        self.node = node
        self.publish_commands = publish_commands
        self.load_config()
        self._init_ros_interfaces()
        self.initialized = True

        node.get_logger().info("Robot interface initialized")

    def _init_ros_interfaces(self):
        """初始化ROS接口"""
        qos_profile = QoSProfile(
            # reliability=ReliabilityPolicy.RELIABLE,
            # history=HistoryPolicy.KEEP_LAST,
            depth=10)

        if self.publish_commands:
            self.pub_leg_motor_cmd = self.node.create_publisher(
                CmdMotorCtrl, '/leg/cmd_ctrl', qos_profile)
            self.pub_arm_motor_cmd = self.node.create_publisher(
                CmdMotorCtrl, '/arm/cmd_ctrl', qos_profile)
            self.pub_waist_motor_cmd = self.node.create_publisher(
                CmdMotorCtrl, '/waist/cmd_ctrl', qos_profile)
            if self._fixed_head_position is None:
                self.pub_head_motor_cmd = self.node.create_publisher(
                    CmdMotorCtrl, '/head/cmd_ctrl', qos_profile)

        # 订阅者
        self.sub_leg_state = self.node.create_subscription(
            MotorStatusMsg, '/leg/status', self._leg_motor_status_callback,
            qos_profile)
        self.sub_arm_state = self.node.create_subscription(
            MotorStatusMsg, '/arm/status', self._arm_motor_status_callback,
            qos_profile)
        self.sub_waist_state = self.node.create_subscription(
            MotorStatusMsg, '/waist/status', self._waist_motor_status_callback,
            qos_profile)
        if self._fixed_head_position is None:
            self.sub_head_state = self.node.create_subscription(
                MotorStatusMsg, '/head/status', self._head_motor_status_callback,
                qos_profile)

        #（非电机相关）
        self.sub_imu_xsens = self.node.create_subscription(
            Imu, '/imu/status', self._imu_status_callback, qos_profile)


    def _latest(self, group):
        with self._feedback_lock:
            sample = self._feedback.get(group)
        if self.reference_feedback:
            # 国创入口先等每组首帧，之后复用最后一帧。
            if sample is None:
                raise Empty(f'{group} feedback has not arrived')
            return sample
        if sample is None:
            raise TimeoutError(f'{group} feedback is absent')
        msg, received = sample
        now = time.monotonic()
        if now - received > self.feedback_timeout:
            raise TimeoutError(f'{group} feedback is older than {self.feedback_timeout} s')

        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            raise ValueError(f'Invalid {group} feedback timestamp')
        if stamp.sec or stamp.nanosec:
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            age = (self.node.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if age < 0:
                raise ValueError(f'{group} feedback timestamp is in the future')
            if age > self.feedback_timeout:
                raise TimeoutError(f'{group} sensor sample is older than {self.feedback_timeout} s')
            received = min(received, now - age)
        return msg, received

    def get_imu_data(self):
        msg, received = self._latest('imu')
        values = [msg.euler.yaw, msg.euler.pitch, msg.euler.roll + self.xsense_roll_offset,
                  msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                  msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
        if not self.reference_feedback and not np.isfinite(values).all():
            raise ValueError('Non-finite IMU feedback')
        self.robot_data_.imu_data_[:9] = values
        self.last_received['imu'] = received

    def update_robot_state(self):
        if self.reference_feedback:
            self._update_reference_motor_state()
            return
        rows = np.empty((self.id_map.whole_motor_nums, 4))
        if self._fixed_head_position is not None:
            # Fixed model coordinates are assigned after motor calibration.
            rows[self._head_slice] = 0.
        received = {}
        for group, expected_ids in self._motor_ids_by_group.items():
            msg, received[group] = self._latest(group)
            ids = [status.name for status in msg.status]
            if len(ids) != len(expected_ids) or set(ids) != expected_ids:
                raise ValueError(
                    f'{group} motor feedback IDs {ids} do not match {sorted(expected_ids)}'
                )
            for status in msg.status:
                if status.error:
                    # The vendor defines the bit meanings. Report the raw value and inhibit control.
                    raise ValueError(f'{group} motor {status.name} reported firmware error {status.error:#010x}')
                index = self.id_map.get_index_by_id(status.name)
                rows[index] = status.pos, status.speed, status.current, status.temperature

        if not np.isfinite(rows).all():
            index = np.flatnonzero(~np.isfinite(rows).all(axis=1))[0]
            raise ValueError(f'Non-finite feedback from motor {self.id_map.get_id_by_index(index)}')

        data = self.robot_data_
        joints = slice(self.floating_base_dof, None)
        position = (rows[:, 0] - self.zero_pos) * self.motor_dir + self.zero_offset
        # Keep the single-turn convention. An ambiguous crossing of its branch
        # boundary is rejected below instead of guessing a multi-turn position.
        turns = np.where(position > math.pi, -1.0, np.where(position < -math.pi, 1.0, 0.0))
        position += turns * 2.0 * math.pi
        velocity = rows[:, 1] * self.motor_dir
        torque = rows[:, 2] * self.ct_scale * self.motor_dir
        if self._fixed_head_position is not None:
            position[self._head_slice] = self._fixed_head_position
            turns[self._head_slice] = 0.
        if not np.isfinite([position, velocity, torque]).all():
            raise ValueError('Non-finite calibrated motor feedback')
        if self._motor_feedback_received:
            jumped = np.flatnonzero(np.abs(position - data.q_a_last[joints]) > self.joint_pos_threshold)
            if jumped.size:
                motor_id = self.id_map.get_id_by_index(jumped[0])
                raise ValueError(f'Motor {motor_id} position changed by more than {self.joint_pos_threshold:.3f} rad')

        # Publish a new snapshot only after all groups and calibrated values have passed.
        self.zero_cnt[:] = turns
        data.q_a_[joints] = data.q_a_last[joints] = position
        data.q_dot_a_[joints] = data.qdot_a_last[joints] = velocity
        data.tau_a_[joints] = data.tor_a_last[joints] = torque
        data.temperature_a[:] = rows[:, 3]
        self.last_received.update(received)
        self._motor_feedback_received = True

    def _update_reference_motor_state(self):
        samples = {group: self._latest(group) for group in self._motor_ids_by_group}
        data = self.robot_data_
        joints = slice(self.floating_base_dof, None)
        # 反馈缺轴时沿用上次的电机坐标。WBC 会在本周期内把脚踝状态改为串联坐标。
        data.q_a_[joints] = data.q_a_last[joints]
        data.q_dot_a_[joints] = data.qdot_a_last[joints]
        data.tau_a_[joints] = data.tor_a_last[joints]
        for group, (msg, received) in samples.items():
            # 沿用源包的读取方式，按已知 ID 更新各轴，从反馈原样取值。
            for status in msg.status:
                if status.name in self._isolated_motor_ids:
                    continue
                index = self.id_map.get_index_by_id(status.name)
                if index < 0:
                    continue
                joint = index + self.floating_base_dof
                direction = self.motor_dir[index]
                position = (status.pos - self.zero_pos[index]) * direction + self.zero_offset[index]
                turn = -1. if position > math.pi else 1. if position < -math.pi else 0.
                self.zero_cnt[index] = turn
                data.q_a_[joint] = data.q_a_last[joint] = position + turn * 2.0 * math.pi
                data.q_dot_a_[joint] = data.qdot_a_last[joint] = status.speed * direction
                data.tau_a_[joint] = data.tor_a_last[joint] = status.current * self.ct_scale[index] * direction
                data.temperature_a[index] = status.temperature
            self.last_received[group] = received
        if self._fixed_head_position is not None:
            # 隔离角度直接使用关节坐标，不能经过电机零位或轴向换算。
            head = slice(self.floating_base_dof + self._head_slice.start,
                         self.floating_base_dof + self._head_slice.stop)
            data.q_a_[head] = data.q_a_last[head] = self._fixed_head_position
            data.q_dot_a_[head] = data.qdot_a_last[head] = 0.
            data.tau_a_[head] = data.tor_a_last[head] = 0.
            data.temperature_a[self._head_slice] = 0.
            self.zero_cnt[self._head_slice] = 0.

    def update_sensor_states(self):
        self.get_imu_data()

    def update_robot_data(self, flag: ControlFlag, time_passed: float):
        # 更新传感器数据
        self.update_sensor_states()
        # 更新电机状态数据
        self.update_robot_state()
        # 更新机器人控制命令
        self.update_robot_cmd(flag)
        # 脚踝并联转串联
        self.backup_serial_cmd()
        if not self.sim:
            #真机
            self.ankle_parallel_to_serial()

        # 更新robot_data 时间戳
        self.robot_data_.time_now_ = time_passed

    def backup_serial_cmd(self):
        self.robot_data_.q_d_s_ = self.robot_data_.q_d_.copy()

    def _check_and_clip_joint_limits_fast(
            self, cmd_name: int, position: float) -> tuple[bool, float]:
        """
        快速检查并修正关节位置限位（避免重复查询）
        """
        if not self.sim and self.clip_actions:
            limit = self.id_to_limits[cmd_name]
            clipped_pos = np.clip(position, limit["min"], limit["max"])
            return clipped_pos == position, clipped_pos
        else:
            return True, position

    @timing_decorator
    def convert_to_motor_commands(self):
        """将机器人控制命令转换为电机控制命令"""
        # 使用切片操作一次性复制数据，避免逐个元素赋值
        q_d_reordered = self.robot_data_.q_d_[self.floating_base_dof:]
        qdot_d_reordered = self.robot_data_.q_dot_d_[self.floating_base_dof:]
        tor_d_reordered = self.robot_data_.tau_d_[self.floating_base_dof:]

        # 计算 (q_d_reordered - self.zero_offset) * self.motor_dir + self.zero_pos
        np.subtract(q_d_reordered, self.zero_offset, out=self.temp_q)
        np.multiply(self.zero_cnt, 2.0 * math.pi, out=self._temp_zero_cnt)
        np.subtract(self.temp_q, self._temp_zero_cnt, out=self.temp_q)
        np.multiply(self.temp_q, self.motor_dir, out=self.temp_q)
        np.add(self.temp_q,
               self.zero_pos,
               out=self.robot_data_.q_d_[self.floating_base_dof:])

        # qdot_d和tor_d的计算也可以向量化
        np.multiply(qdot_d_reordered,
                    self.motor_dir,
                    out=self.robot_data_.q_dot_d_[self.floating_base_dof:])
        np.multiply(tor_d_reordered,
                    self.motor_dir,
                    out=self.robot_data_.tau_d_[self.floating_base_dof:])

        # 如果关节被禁用
        if self.disable_joints_:
            self.robot_data_.joint_kp_p_.fill(0.0)
            self.robot_data_.joint_kd_p_.fill(0.0)
            self.robot_data_.tau_d_.fill(0.0)
            self.node.get_logger().warn("Joints disabled!")

    def publish_motor_commands(self, flag: ControlFlag):
        if not self.initialized or not self.publish_commands:
            return
        current_state = self.current_state
        # 发布腿部控制命令
        if self.legs_control_status == [] or current_state in self.legs_control_status:
            leg_msg = CmdMotorCtrl()
            leg_msg.header.stamp = self.node.get_clock().now().to_msg()
            for i in range(self.id_map.leg_motor_nums):
                cmd = MotorCtrl()
                cmd.name = self.id_map.get_id_by_index(i)
                cmd.kp = float(self.robot_data_.joint_kp_p_[i])
                cmd.kd = float(self.robot_data_.joint_kd_p_[i])
                cmd.pos = float(self.robot_data_.q_d_[i +
                                                      self.floating_base_dof])
                cmd.spd = float(
                    self.robot_data_.q_dot_d_[i + self.floating_base_dof])
                cmd.tor = float(
                    self.robot_data_.tau_d_[i + self.floating_base_dof])

                # 检查关节位置限位
                within_limit, cmd.pos = self._check_and_clip_joint_limits_fast(
                    cmd.name, cmd.pos)
                if not within_limit:
                    print(
                        f"Joint (id: {cmd.name}) position {cmd.pos} is out of limits"
                    )
                leg_msg.cmds.append(cmd)
            self.pub_leg_motor_cmd.publish(leg_msg)

        # 只在特定模式下控制腰部
        if current_state in self.waist_control_status:
            # 腰部控制命令
            waist_msg = CmdMotorCtrl()
            waist_msg.header.stamp = self.node.get_clock().now().to_msg()
            for i in range(self.id_map.waist_motor_nums):
                cmd = MotorCtrl()
                motor_idx = i + self.id_map.leg_motor_nums
                cmd.name = self.id_map.get_id_by_index(
                    motor_idx)  # 12 -> 33(yaw)
                cmd.kp = float(self.robot_data_.joint_kp_p_[motor_idx])
                cmd.kd = float(self.robot_data_.joint_kd_p_[motor_idx])
                cmd.pos = float(self.robot_data_.q_d_[motor_idx +
                                                      self.floating_base_dof])
                cmd.spd = float(
                    self.robot_data_.q_dot_d_[motor_idx +
                                              self.floating_base_dof])
                cmd.tor = float(
                    self.robot_data_.tau_d_[motor_idx +
                                            self.floating_base_dof])

                # 检查关节位置限位
                within_limit, cmd.pos = self._check_and_clip_joint_limits_fast(
                    cmd.name, cmd.pos)
                if not within_limit:
                    print(
                        f"Joint (id: {cmd.name}) position {cmd.pos} is out of limits"
                    )
                waist_msg.cmds.append(cmd)
            # print(f'waist_msg {waist_msg}')
            self.pub_waist_motor_cmd.publish(waist_msg)

        # 头部控制命令
        if self.pub_head_motor_cmd is not None and current_state in self.head_control_status:
            head_msg = CmdMotorCtrl()
            head_msg.header.stamp = self.node.get_clock().now().to_msg()
            for i in range(self.id_map.head_motor_nums):
                cmd = MotorCtrl()
                motor_idx = i + self.id_map.leg_motor_nums + self.id_map.waist_motor_nums
                cmd.name = self.id_map.get_id_by_index(motor_idx)
                cmd.kp = float(self.robot_data_.joint_kp_p_[motor_idx])
                cmd.kd = float(self.robot_data_.joint_kd_p_[motor_idx])
                cmd.pos = float(self.robot_data_.q_d_[motor_idx +
                                                      self.floating_base_dof])
                cmd.spd = float(self.robot_data_.q_dot_d_[motor_idx +
                                                          self.floating_base_dof])
                cmd.tor = float(self.robot_data_.tau_d_[motor_idx +
                                                        self.floating_base_dof])

                within_limit, cmd.pos = self._check_and_clip_joint_limits_fast(
                    cmd.name, cmd.pos)
                if not within_limit:
                    print(
                        f"Joint (id: {cmd.name}) position {cmd.pos} is out of limits"
                    )
                head_msg.cmds.append(cmd)
            self.pub_head_motor_cmd.publish(head_msg)

        # 只在特定模式下控制手臂
        if current_state in self.arms_control_status:
            # 手臂控制命令
            arm_msg = CmdMotorCtrl()
            arm_msg.header.stamp = self.node.get_clock().now().to_msg()
            if current_state in self.left_arm_only_status:
                control_index = np.arange(0, 7)
            elif current_state in self.right_arm_only_status:
                control_index = np.arange(self.id_map.arm_motor_nums - 7, self.id_map.arm_motor_nums)
            else:
                control_index = np.arange(0, self.id_map.arm_motor_nums)
            for i in control_index:
                cmd = MotorCtrl()
                motor_idx = (i + self.id_map.leg_motor_nums
                             + self.id_map.waist_motor_nums
                             + self.id_map.head_motor_nums)
                cmd.name = self.id_map.get_id_by_index(motor_idx)
                cmd.kp = float(self.robot_data_.joint_kp_p_[motor_idx])
                cmd.kd = float(self.robot_data_.joint_kd_p_[motor_idx])
                cmd.pos = float(self.robot_data_.q_d_[motor_idx +
                                                      self.floating_base_dof])
                cmd.spd = float(
                    self.robot_data_.q_dot_d_[motor_idx +
                                              self.floating_base_dof])
                cmd.tor = float(
                    self.robot_data_.tau_d_[motor_idx +
                                            self.floating_base_dof])

                # 检查关节位置限位
                within_limit, cmd.pos = self._check_and_clip_joint_limits_fast(
                    cmd.name, cmd.pos)
                if not within_limit:
                    print(
                        f"Joint (id: {cmd.name}) position {cmd.pos} is out of limits"
                    )
                arm_msg.cmds.append(cmd)
            # print(f'arm_msg {arm_msg}')
            self.pub_arm_motor_cmd.publish(arm_msg)

    @timing_decorator
    def send_motor_commands(self, flag: ControlFlag):
        """发布电机控制命令"""
        if not self.initialized or not self.publish_commands:
            return
        if not self.sim:
            #真机
            self.ankle_serial_to_parallel()
        self.convert_to_motor_commands()
        self.publish_motor_commands(flag)

    def _store_feedback(self, group, msg):
        with self._feedback_lock:
            self._feedback[group] = msg, time.monotonic()

    def _leg_motor_status_callback(self, msg):
        self._store_feedback('leg', msg)

    def _arm_motor_status_callback(self, msg):
        self._store_feedback('arm', msg)

    def _waist_motor_status_callback(self, msg):
        self._store_feedback('waist', msg)

    def _head_motor_status_callback(self, msg):
        self._store_feedback('head', msg)

    def _imu_status_callback(self, msg):
        self._store_feedback('imu', msg)

    def ankle_parallel_to_serial(self):
        # 串并联转换：并转串 (类似C++版本中的处理)
        # 提取左右脚两个踝关节（并联关节）
        q_a_p = np.zeros(4)  # 并联关节角度（实际）
        qdot_a_p = np.zeros(4)  # 并联关节速度（实际）
        tor_a_p = np.zeros(4)  # 并联关节力矩（实际）
        q_a_s = np.zeros(4)  # 串联关节角度（实际）
        qdot_a_s = np.zeros(4)  # 串联关节速度（实际）
        tor_a_s = np.zeros(4)  # 串联关节力矩（实际）

        q_a_p[:2] = self.robot_data_.q_a_[
            self.left_ankle_indices]  # 左脚踝关节 (pitch, roll)
        q_a_p[2:] = self.robot_data_.q_a_[
            self.right_ankle_indices]  # 右脚踝关节 (pitch, roll)

        qdot_a_p[:2] = self.robot_data_.q_dot_a_[self.left_ankle_indices]
        qdot_a_p[2:] = self.robot_data_.q_dot_a_[self.right_ankle_indices]

        tor_a_p[:2] = self.robot_data_.tau_a_[self.left_ankle_indices]
        tor_a_p[2:] = self.robot_data_.tau_a_[self.right_ankle_indices]

        self.q_a_p = q_a_p.copy()
        self.qdot_a_p = qdot_a_p.copy()
        self.tor_a_p = tor_a_p.copy()
        if self.debug:
            print("-" * 20 + "并转串联前" + "-" * 20)
            print("q_a_p:", q_a_p)
            print("qdot_a_p:", qdot_a_p)
            print("tor_a_p:", tor_a_p)

        # 计算并转串（正运动学）
        self.fun_s2p.set_p_est(q_a_p, qdot_a_p, tor_a_p)
        self.fun_s2p.calcFK()
        self.fun_s2p.calcIK()

        success, q_a_s, qdot_a_s, tor_a_s = self.fun_s2p.get_s_state()

        if not success:
            raise RuntimeError("Ankle parallel-to-serial conversion failed")
        if self.debug:
            print("-" * 20 + "并转串联后" + "-" * 20)
            print("q_a_s:", q_a_s)
            print("qdot_a_s:", qdot_a_s)
            print("tor_a_s:", tor_a_s)

        # 用串联关节值替换原来的并联关节值
        self.robot_data_.q_a_[self.left_ankle_indices] = q_a_s[:2]  # 左脚踝关节串联值
        self.robot_data_.q_a_[self.right_ankle_indices] = q_a_s[2:]  # 右脚踝关节串联值

        self.robot_data_.q_dot_a_[self.left_ankle_indices] = qdot_a_s[:2]
        self.robot_data_.q_dot_a_[self.right_ankle_indices] = qdot_a_s[2:]

        self.robot_data_.tau_a_[self.left_ankle_indices] = tor_a_s[:2]
        self.robot_data_.tau_a_[self.right_ankle_indices] = tor_a_s[2:]

    def ankle_serial_to_parallel(self):
        # 串转并：将串联关节命令转换为并联关节命令（类似C++版本）
        # 提取踝关节两关节的串联命令
        q_d_p = np.zeros(4)  # 并联关节角度（期望）
        qdot_d_p = np.zeros(4)  # 并联关节速度（期望）
        tor_d_p = np.zeros(4)  # 并联关节力矩（期望）
        q_d_s = np.zeros(4)  # 串联关节角度（期望）
        qdot_d_s = np.zeros(4)  # 串联关节速度（期望）
        tor_d_s = np.zeros(4)  # 串联关节力矩（期望）

        q_d_s[:2] = self.robot_data_.q_d_[self.left_ankle_indices]  # 左脚踝关节串联命令
        q_d_s[2:] = self.robot_data_.q_d_[
            self.right_ankle_indices]  # 右脚踝关节串联命令

        qdot_d_s[:2] = self.robot_data_.q_dot_d_[self.left_ankle_indices]
        qdot_d_s[2:] = self.robot_data_.q_dot_d_[self.right_ankle_indices]

        tor_d_s[:2] = self.robot_data_.tau_d_[self.left_ankle_indices]
        tor_d_s[2:] = self.robot_data_.tau_d_[self.right_ankle_indices]

        q_a_s = np.zeros(4)  # 串联关节角度（实际）
        qdot_a_s = np.zeros(4)  # 串联关节速度（实际）
        q_a_s[:2] = self.robot_data_.q_a_[self.left_ankle_indices]  # 左脚踝关节串联值
        q_a_s[2:] = self.robot_data_.q_a_[self.right_ankle_indices]  # 右脚踝关节串联值
        qdot_a_s[:2] = self.robot_data_.q_dot_a_[
            self.left_ankle_indices]  # 左脚踝关节串联速度
        qdot_a_s[2:] = self.robot_data_.q_dot_a_[
            self.right_ankle_indices]  # 右脚踝关节串联速度

        kp = np.zeros(4)  # 串联关节刚度
        kd = np.zeros(4)  # 串联关节阻尼
        kp[:2] = self.robot_data_.joint_kp_p_[self.left_ankle_indices -
                                              self.floating_base_dof]
        kp[2:] = self.robot_data_.joint_kp_p_[self.right_ankle_indices -
                                              self.floating_base_dof]
        kd[:2] = self.robot_data_.joint_kd_p_[self.left_ankle_indices -
                                              self.floating_base_dof]
        kd[2:] = self.robot_data_.joint_kd_p_[self.right_ankle_indices -
                                              self.floating_base_dof]

        tor_d_s = kp * (q_d_s - q_a_s) + kd * (qdot_d_s - qdot_a_s)

        if self.debug:
            print("-" * 20 + "串转并联前" + "-" * 20)
            print("q_d_s:", q_d_s)
            print("qdot_d_s:", qdot_d_s)
            print("tor_d_s:", tor_d_s)

        # 串转并计算
        self.fun_s2p.set_s_des(q_d_s, qdot_d_s, tor_d_s)
        self.fun_s2p.calc_joint_pos_ref()
        self.fun_s2p.calc_joint_tor_des()
        success, q_d_p, qdot_d_p, tor_d_p = self.fun_s2p.get_p_des()

        if not success:
            raise RuntimeError("Ankle serial-to-parallel conversion failed")
        q_d_p = (tor_d_p - kd * (qdot_d_p - self.qdot_a_p)) / kp + self.q_a_p

        if self.debug:
            print("-" * 20 + "串转并联后" + "-" * 20)
            print("q_d_p:", q_d_p)
            print("qdot_d_p:", qdot_d_p)
            print("tor_d_p:", tor_d_p)

        # 用并联关节命令覆盖原来的串联命令
        self.robot_data_.q_d_[self.left_ankle_indices] = q_d_p[:2]  # 左脚踝关节并联命令
        self.robot_data_.q_d_[self.right_ankle_indices] = q_d_p[2:]  # 右脚踝关节并联命令

        self.robot_data_.q_dot_d_[self.left_ankle_indices] = qdot_d_p[:2]
        self.robot_data_.q_dot_d_[self.right_ankle_indices] = qdot_d_p[2:]

        # self.robot_data_.tau_d_[self.left_ankle_indices] = tor_d_p[:2]
        # self.robot_data_.tau_d_[self.right_ankle_indices] = tor_d_p[2:]
        self.robot_data_.tau_d_[self.left_ankle_indices] = 0.0
        self.robot_data_.tau_d_[self.right_ankle_indices] = 0.0
        # 更新脚踝Kp,Kd
        self.robot_data_.joint_kp_p_[
            self.left_ankle_indices -
            self.floating_base_dof] = kp[:2]
        self.robot_data_.joint_kp_p_[
            self.right_ankle_indices -
            self.floating_base_dof] = kp[2:]
        self.robot_data_.joint_kd_p_[
            self.left_ankle_indices -
            self.floating_base_dof] = kd[:2]
        self.robot_data_.joint_kd_p_[
            self.right_ankle_indices -
            self.floating_base_dof] = kd[2:]

    def update_robot_cmd(self, flag: ControlFlag):
        """更新机器人控制命令"""
        if flag.enable:
            # 使用getattr设置默认值，避免AttributeError
            x_command = getattr(flag, 'x_speed_command', 0.0)
            y_command = getattr(flag, 'y_speed_command', 0.0)
            yaw_command = getattr(flag, 'yaw_speed_command', 0.0)
            self.robot_data_.walk_cmd_ = [x_command, y_command, yaw_command]
        self.robot_data_.control_flag.fsm_state_command = flag.fsm_state_command
        self.robot_data_.control_flag.motion_cmd = flag.motion_cmd

def get_robot_interface(robot_data: RobotData, config_path: str, sim=None) -> RobotInterface:
    """工厂函数，返回机器人接口实例"""
    return RobotInterfaceImpl(robot_data, config_path, sim=sim)
