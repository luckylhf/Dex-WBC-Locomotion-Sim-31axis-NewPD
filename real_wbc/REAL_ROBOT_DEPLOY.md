# 真机部署说明（接管流程与 A→B 接入键改动）

> 适用环境：天工 Dex 本体板（x86_64 / Ubuntu 24.04 / ROS 2 Jazzy），配合厂商 `body_control` / `joystick`、31 轴 Dex-RL 驱动 fork 与本包 `real_wbc`。
> 本文面向现场接管调试，重点说明两个改动的原因：为何必须先停止厂商自带运控，以及为何把 WBC 接入键从 A 改为 B。
> 文中 `/home/ubuntu/` 下的脚本属现场部署环境，不在本发布包内；首次上机需按第 3 节准备。

## 1. 上机前的三项前提

| 前提 | 原因 |
| --- | --- |
| 先停止厂商运控服务 `proc_manager` | 该服务管理的 `xmigcs` 与本包 WBC 使用的厂商 `body_control` 争用同一个 EtherCAT 主站 |
| `body_control`、`joystick`、`real_wbc.node` 以同一用户运行（现场均为 root） | 三者通过 FastDDS 共享内存通信；现场测试中跨用户会收不到话题，启动脚本也要求同一用户 |
| 操作前将手柄 E、F、G、H 四路开关置于中位 | `F == -1.0` 会使 `enable=False`；E/F/G/H 任一路不在中位都会使 `button_pressed_nums != 0`，D、B 处理分支被跳过（按键与轴定义见 5.3 节） |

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

Dex-RL 的 `docs/REAL_ROBOT_DEPLOY.md`（“切换控制权”一节）给出相同结论：运控与 `body_control` 互斥，必须停止 `proc_manager`。

### 2.3 必须停服务，不能只杀进程

- 现场观察到 `proc_manager` 内含触发器：检测到运控节点状态变化后，会在约 **30 秒后重新拉起 `xmigcs`**，再次与 `body_control` 争用控制权。该时间来自本机记录，其他机器的行为以现场为准；
- 因此应执行 `systemctl stop proc_manager` 停止整个服务。若仅用 `pkill` 结束运控进程，重新拉起的 `xmigcs` 仍会占用主站；
- 若停止过程卡在 `deactivating` 不返回，再执行 `systemctl kill -s SIGKILL proc_manager`。出现 “Failed to send signal SIGKILL to auxiliary processes” 提示不代表控制权已释放：命令返回后要确认单元为 `inactive`，并核对 `xmigcs` / `robot_control` 没有残留进程。

### 2.4 启动顺序与自动检查

现场脚本 `start_wbc_real.sh` 在启动前检查 `proc_manager` 是否仍为 active，若仍为 active 则拒绝启动并提示先停止该服务。带 `--publish` 的接管流程依次执行以下四步：

1. `systemctl stop proc_manager`（必要时补 SIGKILL）；
2. `ros2 launch body_control body_control.launch.py`（厂商工作区），等待日志出现 “All devices ready”；
3. `ros2 launch joystick joystick.launch.py`（厂商工作区），提供 `/sbus_data`；
4. 启动 `real_wbc.node --publish`。

以上四步均以 root 执行。

### 2.5 副作用与已知边界

- 停止 `proc_manager` 会一并停止其托管的电源板监控、音频、OTA 与云服务。调试期间可接受，长期运行需另行安排。
- 实测边界：若仅执行 `systemctl start proc_manager` 而 `xmigcs` 尚未真正激活，`body_control` 仍持有 EtherCAT 主站，`/leg/status` 保持稳定，两套控制可短暂共存；一旦 `xmigcs` 被激活并占用 `enp4s0`，冲突即发生。因此仍应先停止运控，再启动本包 WBC。

### 2.6 恢复厂商运控

调试结束需要把控制权交回厂商运控时，按以下顺序操作：

1. 停止 `real_wbc.node`、`joystick` 和 `body_control`，确认没有残留进程；
2. 确认 EtherCAT 主站已释放（`body_control` 已退出、网卡不再被占用）；
3. 再执行 `systemctl start proc_manager`；
4. 按厂商流程恢复 `robot_control`。现场记录称恢复后还需按手柄 A 或通过 APP 指令启动 `robot_control`（厂商侧按键，与 5.2 节的 A→B 改动无关），具体以厂商系统为准。

不要在 `body_control` 仍持有主站时启动 `proc_manager`，否则会回到 2.2 节的争用状态。
或者重新启动机器人也可以达到同样效果。

## 3. 现场环境准备（首次上机）

| 项目 | 现场值 |
| --- | --- |
| Python 虚拟环境 | `/home/ubuntu/wbc_venv`（mujoco 3.11.0、numpy 2.4.6、PyYAML、sptlib_python、scipy、transforms3d） |
| 接管脚本 | `/home/ubuntu/start_wbc_real.sh` |
| 速度工具 | `/home/ubuntu/wbc_move.py`，用法 `python3 wbc_move.py <vx> <vy> <wz> <秒数>` |
| 31 轴 Dex-RL 驱动根 | 传给 `run_real.sh --dex-rl-root` 的目录，需包含 `Deploy_Tienkung`，且 `common/body_id_map.py`、`common/robot_interface.py`、`policy/stop/config/stop.yaml`、`policy/zero/config/zero.yaml` 已扩到 31 轴（含 `head_yaw` / `head_pitch`，电机 ID 1 / 2） |
| 真机配置 | 传给 `run_real.sh --config` 的 31 电机配置文件（`sim=false`、`dt=0.01`、`motor_num: 31`，`zero_pos` / `ct_scale` 等也是 31 项） |

本包入口为 `run_real.sh`，它以 `DEX_WBC_REAL_PYTHON` 指定解释器并转调 `python -m real_wbc.node`。不加 `--publish` 时仅读取反馈并计算指令，不向电机下发。

`real_wbc/node.py` 在初始化 ROS 之前就 `import yaml`，所以运行真机入口的解释器必须能导入 PyYAML，缺依赖会直接退出。Dex-RL 的真机依赖 `Deploy_Tienkung/requirements_24.txt` 已包含 `pyyaml==6.0.3`，其 `init_env.sh` 也会验证 `import yaml`；如果现场 `/home/ubuntu/wbc_venv` 是按这份清单建的，通常无需再装，但仍应在现场解释器里确认一次。本包 `requirements.txt` 面向仿真环境，没有 PyYAML，且 `install.sh` 使用离线 wheel；直接在本包 `.venv` 里跑真机入口会报 `ModuleNotFoundError: No module named 'yaml'`，shadow 模式也一样。

31 轴驱动是本包的前置条件，不是可选项：`node.py` 会校验 31 轴关节顺序、电机 ID、`/head/cmd_ctrl` 发布者和头部反馈，缺少任一项都会在启动或首个控制周期报错。仅把配置里的 `motor_num` 改成 31 不能补齐这些接口。

## 4. 接管与操作顺序

按第 2.4 节完成进程启动后，依下列顺序操作：

```
D  → gotoZERO（回零、预备蹲姿）
B  → gotoWALKAMP（进入行走；现场版本已由 A 键改为 B 键）
摇杆：前后 / 横移 / 旋转调整速度（轴映射见 5.3 节）
或改用 /wbc/cmd_vel（见第 6 节）
C  → 切 STOP，锁存当前姿态（行走中随时可停）
```

操作注意事项：

- **冷启动**：节点要收到一次 `gotoZERO` 才开始控制周期，因此启动后先按 D。此时先按 C 不会下发锁存指令，也不会产生其他动作。
- **F = `axes[7]`**：其值为 `-1.0` 时 `enable=False`，WBC 被直接禁用，D、B 均不生效；F 在 `1.0` 时同样不在中位。
- **E/F/G/H（`axes[4]` / `[7]` / `[5]` / `[6]`）**：任一路不为 `0.0`，`button_pressed_nums != 0`，D、B 的处理分支都会被跳过；摇杆速度指令也会被清零。
- **摇杆回零**：速度请求归零，但仍在 WALKAMP，由规划器收步；**按 C** 才切到 STOP 并锁存当时测得的姿态，不经过收步规划。已在 STOP 时再按 C 不产生新动作。
- **ZERO 就绪**：不是固定等待 1–2 s，而是要求插值完成、腿/腰/头/臂/IMU 反馈新鲜、最大位置误差 ≤ 0.10 rad、最大速度 ≤ 0.20 rad/s，并连续满足 0.20 s。就绪前按 B 会消耗这次请求并打印 `ZERO is not ready.`，需要松开后重按。若现场 `zero.yaml` 沿用 Dex-RL 默认的 `interp_step=0.001`、`interp_max=0.9` 和 0.01 s 控制周期，插值本身约 9 s，不能按 1–2 s 估算。
- **手柄超时**（约 0.3 s 未收到 `/sbus_data`）：进入阻尼停止（Kp 置零、Kd 置一），并输出日志 `Joy timed out. Re-enter ZERO before enabling WBC.`，不是 STOP 的位置保持。

## 5. 接入键 A → B 的两处改动

### 5.1 原设计

进入行走（`gotoZERO → gotoWALKAMP`）原由**手柄 A 键**（SBUS `axes[8]`）触发。按一次 A 同时完成两件事：Dex-RL 手柄逻辑把状态切至 `gotoWALKAMP`；本包 `real_wbc.node` 据此判定为“请求接入 WBC”。

### 5.2 两处必须同时修改

只改其中一处时，单按 B 都无法进入行走，且两种改法的实际后果并不相同：

| 改动范围 | 实际后果 |
| --- | --- |
| 仅改 (a) `node.py` 为 B | Dex-RL 侧仍由 A 切换状态，需先按 A 使状态进入 `gotoWALKAMP`，再按 B 请求接入 |
| 仅改 (b) `joystick.py` 为 B | 按 B 可切到 `gotoWALKAMP`，但 `node.py` 仍等待 A 的边沿，需再按一次 A 才能请求接入 |

**(a) 本包 `real_wbc/node.py`（`receive_joy()`）**：决定是否请求接入 WBC。

```python
pressed = message.axes[9] == 1.0        # 原为 axes[8]（A），改为 axes[9]（B）
...
if not flag.enable or flag.fsm_state_command != 'gotoWALKAMP':
    wbc_requested = False
elif pressed and not b_pressed:         # 边缘触发
    wbc_requested = True
b_pressed = pressed
```

配套修改：变量 `a_pressed` 改名为 `b_pressed`，日志 “press A again” 改为 “press B again”。

**(b) Dex-RL `Deploy_Tienkung/common/joystick.py`（`joy_flag_update()`）**：决定是否把状态切换到 `gotoWALKAMP`。

```python
if button_pressed_nums == 0:
    if self.joy_map.d == 1.0:
        self.joy_flag.fsm_state_command = "gotoZERO"
    elif self.joy_map.b == 1.0 and self.joy_flag.fsm_state_command == "gotoZERO":  # 原为 self.joy_map.a
        self.joy_flag.fsm_state_command = "gotoWALKAMP"
```

此处只改这一行的 `a` → `b`；`F+A`、`E+A` 等 MIMIC 组合键保持不变。

### 5.3 SBUS 轴映射

`/sbus_data`（`sensor_msgs/Joy.axes`）：

| 输入 | 轴 | 取值 |
| --- | --- | --- |
| A / B / C / D | 8 / 9 / 10 / 11 | 未按下 `-1.0`，按下 `1.0` |
| E / F / G / H | 4 / 7 / 5 / 6 | 开关轴，中位 `0.0` |
| 前后 / 横移 / 偏航 | 2 / 3 / 0 | 摇杆量；包内取 `y1` / `x1` / `x2` |

Dex-RL 的 `YUNZHUOMap` 把前后、横移、偏航分别映射到 `y1` / `x1` / `x2`（`axes[2]` / `[3]` / `[0]`），不是同一根摇杆的连续轴；`x2` 还同时用于偏航和高度命令。首次上机应按实际手柄核实，不要把“左摇杆管三项”当成固定结论。
提醒：人手操作遥控器摇杆发出的指令，可能有较大偏差；例如y1前进的时候可能因为手偏带了x1的值，导致走偏。

## 6. ROS 速度接口

WALKAMP 状态下可向 `/wbc/cmd_vel` 发布 `geometry_msgs/Twist`：

- `linear.x`：前后，上限 `0.4` m/s、下限 `-0.3` m/s；
- `linear.y`：横移，±`0.3` m/s；
- `angular.z`：旋转，±`0.45` rad/s；
- ROS 指令优先；停止发布约 `0.5 s` 后回落至摇杆控制；
- 定时发送可使用现场工具：`python3 /home/ubuntu/wbc_move.py <vx> <vy> <wz> <秒数>`。

## 7. 与当前发布包的差异（上机前务必核对）

本文记录的是**现场调试版本**，当前包内代码尚未包含这些改动：

| 项 | 现场版（本文） | 包内 `real_wbc/node.py` |
| --- | --- | --- |
| WBC 接入键 | `axes[9]`（B） | `axes[8]`（A），见 `real_wbc/node.py:169` |
| 请求标志变量名 | `b_pressed` | `a_pressed` |
| `/wbc/cmd_vel` 订阅 | 有 | 无（仅订阅 `/sbus_data`） |

另有一处描述差异：现场笔记写“直接给 29 个电机下发指令”，而包内契约 `bundle/contract.json` 为 31 个关节（含 `head_yaw_joint`、`head_pitch_joint`），以包内契约为准。29 正好是 Dex-RL `rl_control` 的接口规模（12 腿 + 3 腰 + 14 臂）；本包在这 29 轴之外再加两根头轴。现场笔记可能统计的是旧栈或腿/腰/臂三组，具体仍以现场驱动的报文为准。

将现场改动回流至本包需完成三项：修改 `real_wbc/node.py` 的按键与变量名、为其增加 `/wbc/cmd_vel` 订阅、在 Dex-RL 侧修改 `Deploy_Tienkung/common/joystick.py` 的对应行。

这三项是现场版相对包内代码的行为改动，不代表“在 stock Dex-RL 上改一个 `motor_num` 就能上机”。31 轴驱动 fork 是上机前置条件，见第 3 节。

## 8. 常见问题

| 现象 | 排查方向 |
| --- | --- |
| `body_control` 初始化失败，或 `/leg/status` 反馈间断 | `proc_manager` 未停干净：确认 `systemctl is-active proc_manager` 为 inactive，并核对 `xmigcs` / `robot_control` 无残留进程 |
| 停止运控约 30 s 后控制权又被夺回 | 本机观察到的现象：只结束了进程而未停服务，改用 `systemctl stop proc_manager` |
| `systemctl stop` 卡在 `deactivating` | 补执行 `systemctl kill -s SIGKILL proc_manager`；辅助进程的 SIGKILL 提示不代表已释放，仍需确认单元 inactive 且无残留 |
| 话题收不到数据或手柄无响应 | 确认三个进程是否为同一用户，以及各方 `ROS_DOMAIN_ID` 是否一致；现场跨用户曾导致共享内存不通 |
| 单按 B 无法进入行走 | 检查 5.2 节两处改动是否都已实施 |
| 按 D、B 无反应 | 检查 E、F、G、H 四路开关是否都处于中位（`axes[4]` / `[7]` / `[5]` / `[6]`） |
| 日志 `Another ROS node is publishing on the Dex-RL motor command topics` | 仍有其他节点在发布 `/leg` `/waist` `/head` `/arm` 的 `cmd_ctrl`，先停止该节点 |
| 日志 `ZERO is not ready.` | 回零尚未满足就绪条件；松开接入键，等待插值完成和反馈稳定后再按。就绪判据见第 4 节，不要按固定 1–2 s 估算 |
| 启动即报 `ModuleNotFoundError: No module named 'yaml'` | 当前解释器缺 PyYAML；按第 3 节核对。Dex-RL 的 `requirements_24.txt` 已含 `pyyaml`，本包 `.venv` 面向仿真未包含 |
| 启动报 `Dex-RL motor count differs from the WBC contract` 或缺少 `/head/cmd_ctrl` | `--dex-rl-root` 指向的不是 31 轴驱动 fork；按第 3 节核对 `body_id_map`、`robot_interface` 和 STOP/ZERO 配置 |

## 9. 相关文件

- 本包：`real_wbc/node.py`（按键与命令话题）、`real_wbc/control.py`（硬件周期与策略）、`bundle/contract.json`（关节顺序、Q0、Kp/Kd、动作缩放）、`run_real.sh`
- Dex-RL：`Deploy_Tienkung/common/joystick.py`（`joy_map.b` 触发 WALKAMP）、`Deploy_Tienkung/common/robot_interface.py`（电机话题与反馈）、`Deploy_Tienkung/common/body_id_map.py`（31 轴 ID 映射）、`Deploy_Tienkung/policy/stop/config/stop.yaml`、`Deploy_Tienkung/policy/zero/config/zero.yaml`、`docs/REAL_ROBOT_DEPLOY.md`
- 现场：`/home/ubuntu/start_wbc_real.sh`、`/home/ubuntu/wbc_move.py`、`/home/ubuntu/wbc_venv`

---

Ciallo～(∠・ω< )⌒☆！ **Powered by Loong**
📬 Contact: [luckylhf@126.com](mailto:luckylhf@126.com)