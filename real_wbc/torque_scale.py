"""Motor-current to feedback-torque profiles for the 31-axis Dex."""

from dex_mimic.deployment.motor_layout import motor_layout


# CAN ID: (DEX SDK 260814, original Dex-RL-31axis config), in N·m/A.
#
# 3.0 DEX 默认值取自《天工行者 DEX SDK 文档（260814）》第 2–4 页的扭矩系数列。
# 规格表：https://zitd5je6f7j.feishu.cn/wiki/DiYewtlOFiwXEYkbMEsch4GBnvh
# 模型包本地副本：Tienkung_Dex_Model_All/docs/天工行者DEX SDK 文档.pdf
# NewPD 启动时按 CAN ID 排列系数，驱动用反馈电流 × ct_scale × 电机方向
# 计算估算力矩。即使使用现场 YAML，NewPD 的默认换算仍是 SDK 这一列。
# MotorStatus.current 标为 A。3.0 固件的实测电流类型（有符号 Iq、峰值/RMS）
# 以及与 SDK 系数对应的力矩端，需用厂商定义或同一台设备的输出端实测数据确认。
# 3.0 示例依赖 xos 消息包：https://github.com/Open-X-Humanoid/xhumanoid_sdk
#
# legacy 的 29 项非头轴与天工 2 系公开 tg22_config.yaml 完全一致。头部 3.207
# 是本地旧驱动扩到 31 轴时的占位值。旧 C++ 实际只为前 12 个腿轴加载
# 换算系数，按 one.current × ct_scale 计算反馈，再乘轴向并把并联踝反馈转为串联坐标。
# 旧表（腰部标记待更新）：
# https://github.com/Open-X-Humanoid/Deploy_Tienkung/blob/1f2b8b8071398d65bc2b085570b2520449b633e9/rl_control_new/config/tg22_config.yaml#L1-L18
# 加载及换算：
# https://github.com/Open-X-Humanoid/Deploy_Tienkung/blob/1f2b8b8071398d65bc2b085570b2520449b633e9/rl_control_new/src/plugins/rl_control_new/src/RLControlNewPlugin.cpp#L135-L139
# https://github.com/Open-X-Humanoid/Deploy_Tienkung/blob/1f2b8b8071398d65bc2b085570b2520449b633e9/rl_control_new/src/plugins/rl_control_new/src/RLControlNewPlugin.cpp#L265-L285
# https://github.com/Open-X-Humanoid/Deploy_Tienkung/blob/1f2b8b8071398d65bc2b085570b2520449b633e9/rl_control_new/src/plugins/rl_control_new/src/RLControlNewPlugin.cpp#L375-L402
# Lite SDK §1.2 列出额定/峰值力矩，缺少同一工况的实测电流：
# https://www.x-humanoid.com/download/SDK.pdf#page=4
#
# 台架反算复核（东茂 48 V 堵转表）。同工况配对相电流 I 与输出力矩 τ，
# 对 τ = Kt * I + b 做最小二乘拟合，斜率 Kt 的单位为 N·m/A。
# EC-A8112-P1-18，9–17 A 内 9 点，Kt = 2.0269，标称 2.10（手册第 19–20 页）。
# https://joint.dongmao-drive.com/static/file/joint2.pdf#page=20
# EC-A10020-P1-12，10–30 A 内 10 点，Kt = 2.4955，标称 2.50（第 29–30 页）。
# https://joint.dongmao-drive.com/static/file/joint2.pdf#page=30
# A8112 的峰值规格比 90 / 60 = 1.50。拟合取同工况的相电流与输出力矩，
# 单独列出的电流、力矩上限或母线电流无法替代这组数据。
# 上述模组仅为旧驱动同型号系列的参考。完整子型号与 2.0 Lite 的逐轴装机关系
# 待核实，台架斜率用于复核换算方法，旧表 3.207、2.673 的原始标定数据仍缺失。
# https://github.com/Open-X-Humanoid/TienKung_ROS/blob/0de1518314c9fd3cfecf4cb4643e7b154c1ece6b/src/body_control/param/motor_setting_simple.yaml#L1-L16
TORQUE_SCALE_BY_ID = {
    1: (2.16, 3.207),
    2: (2.16, 3.207),
    11: (4.60, 3.207),
    12: (4.60, 2.28),
    13: (2.70, 5.89),
    14: (2.70, 5.89),
    15: (1.70, 3.35),
    16: (1.70, 2.30),
    17: (1.70, 2.30),
    21: (4.60, 3.207),
    22: (4.60, 2.28),
    23: (2.70, 5.89),
    24: (2.70, 5.89),
    25: (1.70, 3.35),
    26: (1.70, 2.30),
    27: (1.70, 2.30),
    31: (2.44, 3.207),
    32: (2.44, 3.207),
    33: (3.20, 3.207),
    51: (2.10, 2.10),
    52: (2.10, 2.10),
    53: (2.44, 3.207),
    54: (3.26, 2.673),
    55: (2.60, 2.60),
    56: (2.60, 2.60),
    61: (2.10, 2.10),
    62: (2.10, 2.10),
    63: (2.44, 3.207),
    64: (3.26, 2.673),
    65: (2.60, 2.60),
    66: (2.60, 2.60),
}


def add_torque_scale_argument(parser):
    parser.add_argument('--ct-scale-profile', choices=('sdk', 'legacy', 'config'), default='sdk',
                        help='Feedback torque scale: DEX SDK (default), original 31-axis driver, or --config values')


def torque_scales(profile, joint_names):
    if profile == 'config':
        return None
    _, ids, _ = motor_layout(joint_names)
    if set(ids) != TORQUE_SCALE_BY_ID.keys():
        raise ValueError('Torque scale profile requires the 31-axis Dex motor IDs')
    column = ('sdk', 'legacy').index(profile)
    return tuple(TORQUE_SCALE_BY_ID[motor_id][column] for motor_id in ids)
