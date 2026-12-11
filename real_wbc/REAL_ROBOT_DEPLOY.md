# NewPD 真机部署说明

适用环境为天工 Dex 本体板（x86_64、Ubuntu 24.04、ROS 2 Jazzy），配合仓库和发行压缩包内的 `Dex-RL-31axis/` 驱动、本包 `real_wbc`，以及厂商 `body_control` 和 `joystick`。厂商 XOS 硬件工作区和本机标定由现场提供。旧现场的 `/home/ubuntu/start_wbc_real.sh` 与 `/home/ubuntu/wbc_move.py` 是独立工具。本包入口为 `run_real.sh`。

## 1. 上机前的三项前提

| 前提 | 原因 |
| --- | --- |
| 先停止厂商运控服务 `proc_manager` | 该服务管理的 `xmigcs` 与本包 WBC 使用的厂商 `body_control` 争用同一个 EtherCAT 主站 |
| `body_control`、`joystick`、`real_wbc.node` 以同一用户运行 | 现场用 FastDDS 共享内存时，跨用户曾导致收不到话题。既有现场以 root 运行 |
| 操作前将手柄 E、F、G、H 四路开关置于中位 | `F == -1.0` 会禁用控制。其余非中位状态也会影响 D 和 WBC 接入条件 |

## 2. 为何必须停止厂商运控

### 2.1 真机上的控制栈与硬件层

| 控制栈 | 组成 | 说明 |
| --- | --- | --- |
| 厂商运控（下文简称运控） | `proc_manager` 服务 → `xmigcs` / `robot_control` | 机器人自带的运动控制与自主导航，开机由 systemd 自启 |
| 厂商硬件层 | `body_control`（EtherCAT 驱动）、`joystick`（`/sbus_data`） | 来自本体板 `/home/ubuntu/xos` 的厂商工作区，不属于 Dex-RL 仓库 |
| 本包 WBC | `real_wbc.node` + Dex-RL `Deploy_Tienkung` 的 Python 库 | `real_wbc.node` 导入 `JoystickHumanoid`、`RobotInterfaceImpl`、`FSMStateStop/Zero`，替代 Dex-RL 的 `rl_control`；策略与 31 轴契约来自本包 |

### 2.2 根因：EtherCAT 主站是独占资源

- `body_control` 通过 SOEM EtherCAT 访问网卡 `enp4s0`，需要 `CAP_NET_RAW` 原始套接字；
- 运控的 `xmigcs` 独占**同一张网卡**上的同一个 EtherCAT 主站；
- 一张网卡在同一时刻只允许一个 EtherCAT 主站。两套控制栈同时运行时，表现为初始化失败、`/leg/status` 反馈间断、双方反复夺控、机器人动作异常，属于会危及真机安全的状态。

原 29 轴 Dex-RL 的现场记录同样要求停止 `proc_manager`，释放运控与 `body_control` 争用的主站。

### 2.3 必须停服务，不能只杀进程

- 现场观察到 `proc_manager` 内含触发器：检测到运控节点状态变化后，会在约 **30 秒后重新拉起 `xmigcs`**，再次与 `body_control` 争用控制权。该时间来自本机记录，其他机器的行为以现场为准；
- 因此应执行 `systemctl stop proc_manager` 停止整个服务。若仅用 `pkill` 结束运控进程，重新拉起的 `xmigcs` 仍会占用主站；
- 若停止过程卡在 `deactivating` 不返回，再执行 `systemctl kill -s SIGKILL proc_manager`。出现 “Failed to send signal SIGKILL to auxiliary processes” 提示不代表控制权已释放：命令返回后要确认单元为 `inactive`，并核对 `xmigcs` / `robot_control` 没有残留进程。

### 2.4 启动顺序

确认 `proc_manager` 已停止且原厂运控进程已退出后，按第 3 节运行 `./run_real.sh`。脚本通过 `real.launch.py` 检查旧运控和已有的话题端点，再启动厂商 `body_control` 和 `joystick`。四组电机、IMU 和手柄反馈到达后启动 31 轴 NewPD。30 秒未收到所需反馈时，launch 报出缺失话题并退出。面向真机下发的启动还会检查四组电机命令订阅端。

分开调试时，在厂商环境运行 `ros2 launch body_control body_control.launch.py` 和 `ros2 launch joystick joystick.launch.py`，确认设备就绪和 `/sbus_data` 有反馈，再用 `./run_real.sh --controller-only` 启动 NewPD。用同一用户启动三个节点。旧现场以 root 运行。

### 2.5 副作用与已知边界

- 停止 `proc_manager` 会一并停止其托管的电源板监控、音频、OTA 与云服务。调试期间可接受，长期运行需另行安排。
- 实测边界：若仅执行 `systemctl start proc_manager` 而 `xmigcs` 尚未真正激活，`body_control` 仍持有 EtherCAT 主站，`/leg/status` 保持稳定，两套控制可短暂共存；一旦 `xmigcs` 被激活并占用 `enp4s0`，冲突即发生。因此仍应先停止运控，再启动本包 WBC。

### 2.6 恢复厂商运控

调试结束需要把控制权交回厂商运控时，按以下顺序操作：

1. 停止 `real_wbc.node`、`joystick` 和 `body_control`，确认没有残留进程；
2. 确认 EtherCAT 主站已释放（`body_control` 已退出、网卡不再被占用）；
3. 再执行 `systemctl start proc_manager`；
4. 按厂商流程恢复 `robot_control`。历史现场记录里，恢复后还需按手柄 A 或通过 APP 启动厂商 `robot_control`，以现场固件的操作说明为准。

不要在 `body_control` 仍持有主站时启动 `proc_manager`，否则会回到 2.2 节的争用状态。
或者重新启动机器人也可以达到同样效果。

## 3. 准备 Jazzy 环境并预检

`install.sh` 和随包离线 wheel 供 **Python 3.11 仿真**使用。真机与 shadow 使用 **Jazzy 的 CPython 3.12**，并从厂商工作区加载 ROS 消息。真机依赖清单固定使用 MuJoCo **3.11.0** 读取 100K MJB。Dex-RL 自身的 `Deploy_Tienkung/requirements_24.txt` 固定为 3.8.0，应使用本包的真机清单建立独立环境。

从本包根目录运行。启动默认选择随包驱动，也可用 `--dex-rl-root` 指定包含 `Deploy_Tienkung/` 的其他根目录。将标定文件、Python 环境和 XOS 工作区路径按现场调整，再以运行节点的用户准备环境。[随包驱动](../Dex-RL-31axis/Deploy_Tienkung/README.md) · [驱动关键文件校验](../release/provenance.json)

```bash
export DRIVER_ROOT="$PWD/Dex-RL-31axis"
export ROBOT_CONFIG=/home/ubuntu/robot_config/dex31_calibrated.yaml
export DEX_WBC_REAL_PYTHON=/home/ubuntu/wbc_venv/bin/python
source /opt/ros/jazzy/setup.bash
source /home/ubuntu/xos/install/setup.bash

/usr/bin/python3.12 -m venv --system-site-packages /home/ubuntu/wbc_venv
"$DEX_WBC_REAL_PYTHON" -m pip install -r real_wbc/requirements.txt \
  "$DRIVER_ROOT/Deploy_Tienkung/lib/24/sptlib_python-0.1.0-cp312-cp312-linux_x86_64.whl"
"$DEX_WBC_REAL_PYTHON" -m pip check
```

随包驱动的 Jazzy 消息包为 `Deploy_Tienkung/lib/24/ros-jazzy-bodyctrl-msgs_0.0.0-0noble_amd64.deb`。现场已能加载厂商对应的 `bodyctrl_msgs` 时沿用现场消息环境。现场离线安装需预先准备清单和依赖所需的 CPython 3.12 wheel。厂商 `body_control` 和 `joystick` 随机器人工作区提供。运行 `run_real.sh` 时，NewPD 直接从指定目录导入驱动源码。接管时只启动厂商硬件层和 NewPD。

全栈启动会先离线预检 Python 与 Jazzy、ROS 消息类型支持、SPT 解算器加载、驱动接口、31 轴映射、STOP/ZERO 配置和 100K 模型回放。也可以单独运行预检，期间无 ROS 节点、订阅和电机命令发布端。

```bash
PYTHONNOUSERSITE=1 "$DEX_WBC_REAL_PYTHON" -m real_wbc.check_env \
  --dex-rl-root "$DRIVER_ROOT" --config "$ROBOT_CONFIG"
```

准备完成后直接启动。脚本使用现有 XOS 环境，也可通过 `DEX_WBC_XOS_SETUP` 指定本机的 XOS `setup.bash`。标定可通过 `ROBOT_CONFIG` 或 `--config` 指定。全栈启动加 `--publish` 时需指定本机标定。

```bash
./run_real.sh
```

默认 shadow。将手柄 E/F/G/H 和摇杆置于中位，再按一次 D，触发反馈校验和控制计算。看到 `Entered ZERO` 表示首轮计算完成。确认现场反馈和控制权后，退出 shadow，再用同一命令加 `--publish` 启动。

现场标定文件可从配套驱动的 `Deploy_Tienkung/config/dex_config_real.yaml` 模板复制，再填写本机标定值。启动和预检使用以下配置要求。 [配置检查代码](node.py#L90-L143)

- 顶层字段为 `sim: false`、`dt: 0.01`、`motor_num: 31`。
- `robot_interface.zero_pos` 和 `robot_interface.ct_scale` 各含 31 个有限值，`ct_scale` 全部为正数，即使选择 `sdk` 也须保留。`joint_limits` 提供每轴有限的 `min` 和 `max`，且 `min < max`。`clip_actions` 为布尔值，`xsense_data_roll_offset` 为有限数值，并保留模板中的各组控制模式列表和电机启用设置。
- `joystick` 保留各方向速度上限、偏置以及最大、初始和最小高度。各字段须为有限值，速度上限非负，高度满足 `0 < min_height ≤ initial_height ≤ max_height`。

核对四组实际反馈，尤其 `/head/status` 的 ID 1 和 2，确认轴向、编码器零位、单圈角度约定、脚踝 SPT 变换及固件消息格式。跨越归一化的 ±π 后如反馈产生超过 π 的跳变，驱动会将该帧视为异常。

反馈力矩按电流乘 `ct_scale` 再乘电机方向计算。预检和启动使用同一参数选择换算系数。

| 参数 | 系数来源 |
| --- | --- |
| `--ct-scale-profile sdk`（默认） | DEX SDK 260814 的 31 轴规格。头 yaw、pitch 为 2.16 N·m/A，双臂 J5–J7 为 1.70 N·m/A。 |
| `--ct-scale-profile legacy` | 原 Dex-RL-31axis 驱动完整 31 轴系数。 |
| `--ct-scale-profile config` | 当前 YAML 的 `robot_interface.ct_scale`，用于现场有独立扭矩标定的情况。 |

`--config` 指定现场 YAML 时，默认仍用 `sdk` 换算。启动日志会打印所选档位。SDK 的电流口径及反馈力矩精度待真机确认。 [两套系数与 CAN ID](torque_scale.py)

### 3.1 头部固定时测试其余 29 轴

`--disable-head YAW_RAD PITCH_RAD` 跳过头部电机收发。两个值依次是头部偏航、俯仰在**关节坐标系**中的实际固定角度，单位为 rad。下例适用于两轴固定在标定零位的情况。

```bash
./run_real.sh --disable-head 0.0 0.0 --config "$ROBOT_CONFIG"
```

该参数只控制 NewPD 的收发。带电测试前，在硬件侧确认头部已独立禁能、可靠固定，并确认启动 XOS 后头部仍保持禁能。上述命令默认运行 shadow。核对影子测试后，现场可显式加 `--publish` 并使用本机 31 轴标定。已经启动厂商节点时，可同时加 `--controller-only`。

启用时 NewPD 等待腿、腰、臂、IMU 和手柄反馈，并在 ZERO、STOP、WBC 和故障阻尼时只向腿、腰、臂发送命令。发现另一个头部命令发布者时终止正常控制。策略仍使用 31 维，在模型中将头部位置、目标和上一拍动作对应到固定姿态，速度取零。结果记录为固定头部条件下的手臂、腿脚专项测试。

## 4. 接管与操作顺序

带 `--publish` 接管后，先按 D 回到 100K Q0。ZERO 就绪后松开 D，摇杆归中，默认按 B 接入 WBC。需要兼容原 A 键的现场，在 `run_real.sh` 参数里加 `--walk-button a`。

```
D  → gotoZERO（回零、预备蹲姿）
B  → gotoWALKAMP（默认接入键）
摇杆保持归中，等待约 0.30 s 的姿态过渡结束
摇杆：前后 / 横移 / 旋转调整速度（轴映射见第 5 节）
或改用 /wbc/cmd_vel（见第 6 节）
C  → 正常启用时切 STOP，锁存当前姿态
```

操作注意事项：

- **冷启动**：节点要收到一次 `gotoZERO` 才开始控制周期，因此启动后先按 D。此时先按 C 不会下发锁存指令，也不会产生其他动作。
- **WBC 行走就绪**要求进入 `WALKAMP` 后收到一次零速度摇杆指令，并完成 30 个 100 Hz 周期的姿态过渡。`Entered WBC` 日志表示状态已进入。若进入后未曾归中，归中一次即可满足零指令条件。过渡完成后再推杆，或发送 ROS 速度。
- **F = `axes[7]`**。`-1.0` 禁用控制并触发故障路径，按 C 也按故障路径处理。F 在 `1.0` 时同样属于离中位。
- **E/F/G/H（`axes[4]` / `[7]` / `[5]` / `[6]`）**。任一路离中位都会禁止正常的 D 回零和 B 接入，也会屏蔽行走速度指令。
- **摇杆回零**后仍在 `WALKAMP`，由规划器收步。**C** 在手柄启用、反馈有效且控制正常时切到 STOP，直接锁存实测姿态。已在 STOP 时再按 C 不产生新动作。
- **锁姿增益**采用 `bundle/contract.json` 的 31 轴 Kp/Kd，与 NewPD 仿真按 C、真机 ZERO 和 WBC 相同。启动时由 NewPD 加载这组增益，真机脚踝仍经串并联换算。
- **ZERO 就绪**要求插值完成，腿、腰、头、臂和 IMU 的反馈年龄均 ≤ 0.10 s，最大位置误差 ≤ 0.10 rad、最大速度 ≤ 0.20 rad/s，并连续满足 0.20 s。就绪前触发接入需松开按键后重按。若 `zero.yaml` 使用默认 `interp_step=0.001`、`interp_max=0.9`，100 Hz 下插值约 9 s。
- **手柄失联或控制故障**会撤销 WBC。此前已尝试下发且命令端仍独占时，故障路径尝试发送仅阻尼命令 `Kp=0/Kd=1`。恢复需要新鲜反馈、新的 D 按键边沿进入 ZERO，待就绪后再按接入键。手柄反馈超时为 0.3 s。驱动报告非零电机错误时会保留错误码供现场查询。
- **位置限位**由 100K 策略运行时对全部 31 轴的串联关节位置目标实施。Dex-RL 驱动在完成零位、轴向和脚踝转换后，按本机配置的 `clip_actions` 决定是否在电机坐标下额外限幅。该开关和标定由现场配置提供。

## 5. SBUS 轴映射

`/sbus_data` 使用 `sensor_msgs/msg/Joy`。

| 输入 | 轴 | 取值 |
| --- | --- | --- |
| A / B / C / D | 8 / 9 / 10 / 11 | 未按下 `-1.0`，按下 `1.0` |
| E / F / G / H | 4 / 7 / 5 / 6 | 开关轴，中位 `0.0` |
| 前后 / 横移 / 偏航 | 2 / 3 / 0 | 摇杆量；包内取 `y1` / `x1` / `x2` |

按现场手柄核实轴向。手要前推时若混入横移摇杆分量，控制器会同时收到横移指令。

各方向按从中位到满杆的行程线性映射，再取最近的一档。中位 ±5% 回零。平移每档为 0.05 m/s，前进满杆为 0.40 m/s，后退和左右横移满杆为 0.30 m/s。转向每档为 0.05 rad/s，左右满杆为 ±0.45 rad/s。现场 `joystick` 速度上限可进一步限制摇杆，若上限落在两档之间，满杆取其下方一档。

## 6. ROS 速度接口

按第 4 节完成 WBC 姿态过渡和摇杆归中后，手柄仍新鲜、启用并处于允许行走的开关位置时，节点才采用 `/wbc/cmd_vel` 上的 `geometry_msgs/msg/Twist`。就绪前收到的速度会丢弃，就绪后重新发送。

| 字段 | 速度范围 |
| --- | --- |
| `linear.x` 前后 | −0.30 至 0.40 m/s |
| `linear.y` 横移 | ±0.30 m/s |
| `angular.z` 偏航 | ±0.45 rad/s |

ROS 速度取有限值并按上表的全局范围限幅。现场 `joystick` 上限和 0.05 档位仅用于摇杆。新鲜 ROS 速度优先，最后一条消息收到 0.5 s 后回到手柄速度。需要在回落后保持站立时，将摇杆归中。STOP、ZERO、禁用及故障都会清掉此前的 ROS 速度。旧现场工具 `wbc_move.py` 可选，现场也可直接通过该话题发送所需的速度。

## 7. 常见问题

| 现象 | 排查方向 |
| --- | --- |
| `body_control` 初始化失败，或 `/leg/status` 反馈间断 | `proc_manager` 未停干净：确认 `systemctl is-active proc_manager` 为 inactive，并核对 `xmigcs` / `robot_control` 无残留进程 |
| 停止运控约 30 s 后控制权又被夺回 | 本机观察到的现象：只结束了进程而未停服务，改用 `systemctl stop proc_manager` |
| `systemctl stop` 卡在 `deactivating` | 补执行 `systemctl kill -s SIGKILL proc_manager`；辅助进程的 SIGKILL 提示不代表已释放，仍需确认单元 inactive 且无残留 |
| 话题收不到数据或手柄无响应 | 确认三个进程是否为同一用户，以及各方 `ROS_DOMAIN_ID` 是否一致；现场跨用户曾导致共享内存不通 |
| 单按 B 无法进入行走 | 确认接入键参数、31 轴驱动版本、开关中位及 ZERO 就绪。若已进入 WBC，先归中并等姿态过渡结束 |
| 按 D、B 无反应 | 检查 E、F、G、H 四路开关是否都处于中位（`axes[4]` / `[7]` / `[5]` / `[6]`） |
| 日志 `Another ROS node is publishing on the Dex-RL motor command topics` | 仍有其他节点在发布 `/leg` `/waist` `/head` `/arm` 的 `cmd_ctrl`，先停止该节点 |
| 日志 `ZERO is not ready.` | 回零尚未满足就绪条件；松开接入键，等待插值完成和反馈稳定后再按。就绪判据见第 4 节，不要按固定 1–2 s 估算 |
| 启动时报 PyYAML、ROS 消息或 SPT 导入错误 | 用第 3 节的 Jazzy Python 3.12 环境重新预检 |
| 启动报 `Dex-RL motor count differs from the WBC contract` | 按第 3 节核对 `--dex-rl-root`、`body_id_map` 和现场 YAML |
| 带 `--publish` 启动时报缺少 `/head/cmd_ctrl` 等电机命令发布端 | 确认配套 31 轴驱动支持四组电机命令发布端。Shadow 模式的发布端保持关闭 |
| 带 `--publish` 运行时报 `Missing motor command subscribers` | 检查厂商 `body_control` 是否已就绪，并确认四组命令话题的订阅与 `ROS_DOMAIN_ID` |

## 8. 现场验收范围

历史现场调试版有带电站走记录。本版本的接管、STOP 增益、影子模式和故障恢复逻辑仍需在实际固件及标定配置上验收。验收依次记录 shadow 反馈、吊挂 ZERO/STOP、WBC 接入、速度回落和故障恢复，保留现场固件版本、配置和报文。

[离线预检](check_env.py) · [真机依赖](requirements.txt) · [控制契约](../bundle/contract.json) · [发布记录](../release/provenance.json)

---

Ciallo～(∠・ω< )⌒☆！ **Powered by Loong**
📬 Contact: [luckylhf@126.com](mailto:luckylhf@126.com)
