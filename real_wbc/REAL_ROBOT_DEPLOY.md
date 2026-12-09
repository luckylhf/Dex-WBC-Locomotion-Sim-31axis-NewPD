# 真机部署说明（接管流程与 A→B 接入键改动）

> 适用环境：天工 Dex 本体板（x86_64 / Ubuntu 24.04 / ROS 2 Jazzy），配合 Dex-RL 驱动与本包 `real_wbc`。
> 本文面向现场接管调试，重点说明两个改动的原因：为何必须先停止厂商自带运控，以及为何把 WBC 接入键从 A 改为 B。
> 文中 `/home/ubuntu/` 下的脚本属现场部署环境，不在本发布包内；首次上机需按第 3 节准备。

## 1. 上机前的三项前提

| 前提 | 原因 |
| --- | --- |
| 先停止厂商运控服务 `proc_manager` | 该服务管理的 `xmigcs` 与本包使用的 `body_control` 争用同一个 EtherCAT 主站 |
| `body_control`、`joystick`、`real_wbc.node` 以同一用户运行（现场均为 root） | 三者通过 FastDDS 共享内存通信，跨用户无法收到话题 |
| 操作前将手柄 E、F 两路开关置于中位 | F 未回中位会使 `enable=False`；E 未回中位会使按键处理分支被跳过（按键定义见第 4 节） |

## 2. 为何必须停止厂商运控

### 2.1 真机上并存两套控制栈

| 控制栈 | 组成 | 说明 |
| --- | --- | --- |
| 厂商运控（下文简称运控） | `proc_manager` 服务 → `xmigcs` / `robot_control` | 机器人自带的运动控制与自主导航，开机由 systemd 自启 |
| 本包 WBC | `body_control`（Dex-RL）+ `real_wbc.node`（本包策略） | 向电机下发 31 轴关节指令 |

### 2.2 根因：EtherCAT 主站是独占资源

- `body_control` 通过 SOEM EtherCAT 访问网卡 `enp4s0`，需要 `CAP_NET_RAW` 原始套接字；
- 运控的 `xmigcs` 独占**同一张网卡**上的同一个 EtherCAT 主站；
- 一张网卡在同一时刻只允许一个 EtherCAT 主站。两套控制栈同时运行时，表现为初始化失败、`/leg/status` 反馈间断、双方反复夺控、机器人动作异常，属于会危及真机安全的状态。

Dex-RL 官方 `docs/REAL_ROBOT_DEPLOY.md` §3.2 给出相同结论：运控与 `body_control` 互斥，必须停止 `proc_manager`。

### 2.3 必须停服务，不能只杀进程

- `proc_manager` 内含触发器：检测到运控节点状态变化后，会在约 **30 秒后重新拉起 `xmigcs`**，再次与 `body_control` 争用控制权；
- 因此应执行 `systemctl stop proc_manager` 停止整个服务。若仅用 `pkill` 结束运控进程，30 秒后新拉起的 `xmigcs` 仍会重新占用主站；
- 若停止过程卡在 `deactivating` 不返回，再执行 `systemctl kill -s SIGKILL proc_manager`。该命令可能提示 “Failed to send signal SIGKILL to auxiliary processes”，可忽略，随后单元状态变为 `inactive`。

### 2.4 启动顺序与自动检查

现场脚本 `start_wbc_real.sh` 在启动前检查 `proc_manager` 是否仍为 active，若仍为 active 则拒绝启动并提示先停止该服务。带 `--publish` 的接管流程依次执行以下四步：

1. `systemctl stop proc_manager`（必要时补 SIGKILL）；
2. `ros2 launch body_control body_control.launch.py`，等待日志出现 “All devices ready”；
3. `ros2 launch joystick joystick.launch.py`，提供 `/sbus_data`；
4. 启动 `real_wbc.node --publish`。

以上四步均以 root 执行。

### 2.5 副作用与已知边界

- 停止 `proc_manager` 会一并停止其托管的电源板监控、音频、OTA 与云服务。调试期间可接受，长期运行需另行安排。
- 实测边界：若仅执行 `systemctl start proc_manager` 而 `xmigcs` 尚未真正激活，`body_control` 仍持有 EtherCAT 主站，`/leg/status` 保持稳定，两套控制可短暂共存；一旦 `xmigcs` 被激活并占用 `enp4s0`，冲突即发生。因此仍应先停止运控，再启动本包 WBC。

## 3. 现场环境准备（首次上机）

| 项目 | 现场值 |
| --- | --- |
| Python 虚拟环境 | `/home/ubuntu/wbc_venv`（mujoco 3.11.0、numpy 2.4.6、sptlib_python、scipy、transforms3d） |
| 接管脚本 | `/home/ubuntu/start_wbc_real.sh` |
| 速度工具 | `/home/ubuntu/wbc_move.py`，用法 `python3 wbc_move.py <vx> <vy> <wz> <秒数>` |
| Dex-RL 驱动根 | 传给 `run_real.sh --dex-rl-root` 的目录，需包含 `Deploy_Tienkung` |
| 真机配置 | 传给 `run_real.sh --config` 的 31 电机配置文件（`sim=false`、`dt=0.01`） |

本包入口为 `run_real.sh`，它以 `DEX_WBC_REAL_PYTHON` 指定解释器并转调 `python -m real_wbc.node`。不加 `--publish` 时仅读取反馈并计算指令，不向电机下发。

## 4. 接管与操作顺序

按第 2.4 节完成进程启动后，依下列顺序操作：

```
C  → 锁存 STOP
D  → gotoZERO（回零、预备蹲姿，站稳约 1–2 s）
B  → gotoWALKAMP（进入行走；现场版本已由 A 键改为 B 键）
左摇杆：前后 / 横移 / 旋转调整速度
或改用 /wbc/cmd_vel（见第 6 节）
```

操作注意事项：

- **F = `axes[7]`**：其值为 `-1.0` 时 `enable=False`，WBC 被直接禁用，D、B 均不生效；
- **E = `axes[4]`**：其值不为 `0` 时 `button_pressed_nums != 0`，D、B 的处理分支会被跳过；
- 摇杆回零或再次触发 STOP 会收步停车；
- 手柄超时（约 0.3 s 未收到 `/sbus_data`）会强制回到 STOP，并输出日志 `Joy timed out. Re-enter ZERO before enabling WBC.`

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

| 按键 | 轴 | 取值 |
| --- | --- | --- |
| A / B / C / D | 8 / 9 / 10 / 11 | 未按下 `-1.0`，按下 `1.0` |
| E / F / G / H | 4 / 7 / 5 / 6 | 开关轴，中位 `0.0` |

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

另有一处描述差异：现场笔记写“直接给 29 个电机下发指令”，而包内契约 `bundle/contract.json` 为 31 个关节（含 `head_yaw_joint`、`head_pitch_joint`），以包内契约为准。

将现场改动回流至本包需完成三项：修改 `real_wbc/node.py` 的按键与变量名、为其增加 `/wbc/cmd_vel` 订阅、在 Dex-RL 侧修改 `Deploy_Tienkung/common/joystick.py` 的对应行。

## 8. 常见问题

| 现象 | 排查方向 |
| --- | --- |
| `body_control` 初始化失败，或 `/leg/status` 反馈间断 | `proc_manager` 未停干净，用 `systemctl is-active proc_manager` 确认，必要时补 SIGKILL |
| 停止运控约 30 s 后控制权又被夺回 | 只结束了进程而未停服务，改用 `systemctl stop proc_manager` |
| `systemctl stop` 卡在 `deactivating` | 补执行 `systemctl kill -s SIGKILL proc_manager`，辅助进程的 SIGKILL 提示可忽略 |
| 话题收不到数据或手柄无响应 | 确认三个进程是否为同一用户，以及各方 `ROS_DOMAIN_ID` 是否一致 |
| 单按 B 无法进入行走 | 检查 5.2 节两处改动是否都已实施 |
| 按 D、B 无反应 | 检查 E（`axes[4]`）、F（`axes[7]`）是否处于中位 |
| 日志 `Another ROS node is publishing on the Dex-RL motor command topics` | 仍有其他节点在发布 `/leg` `/waist` `/head` `/arm` 的 `cmd_ctrl`，先停止该节点 |
| 日志 `ZERO is not ready.` | 回零尚未站稳，等待 1–2 s 后重新按下接入键 |

## 9. 相关文件

- 本包：`real_wbc/node.py`（按键与命令话题）、`real_wbc/control.py`（硬件周期与策略）、`bundle/contract.json`（关节顺序、Q0、Kp/Kd、动作缩放）、`run_real.sh`
- Dex-RL：`Deploy_Tienkung/common/joystick.py`（`joy_map.b` 触发 WALKAMP）、`Deploy_Tienkung/common/robot_interface.py`、`docs/REAL_ROBOT_DEPLOY.md`
- 现场：`/home/ubuntu/start_wbc_real.sh`、`/home/ubuntu/wbc_move.py`、`/home/ubuntu/wbc_venv`

---

Ciallo～(∠・ω< )⌒☆！ **Powered by Loong**
📬 Contact: [luckylhf@126.com](mailto:luckylhf@126.com)