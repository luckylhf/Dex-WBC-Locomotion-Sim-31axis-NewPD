# NewPD 真机部署说明

适用环境为天工 Dex 本体板（x86_64、Ubuntu 24.04、ROS 2 Jazzy），配合仓库和发行压缩包内的 `Dex-RL-31axis/` 驱动、本包 `real_wbc`，以及厂商 `body_control` 和 `joystick`。厂商 XOS 硬件工作区和本机标定由现场提供。旧现场的 `/home/ubuntu/start_wbc_real.sh` 与 `/home/ubuntu/wbc_move.py` 是独立工具。本包入口为 `run_real.sh`。

流程以 `1817b16` 的现场部署为基础，适用于空手平地站走验收。先[上传并校验](#11-上传部署包并校验)，再[准备环境和预检](#3-准备-jazzy-环境并预检)、[释放控制权并验证 shadow](#34-释放控制权并验证-shadow)，最后[带电接管](#4-接管与操作顺序)。[现场使用的代码版本](https://github.com/luckylhf/Dex-WBC-Locomotion-Sim-31axis-NewPD/tree/1817b16431ae70da615cd823fbccb42a6398ef97)

## 1. 上机前的三项前提

| 前提 | 原因 |
| --- | --- |
| 先停止厂商运控服务 `proc_manager` | 该服务管理的 `xmigcs` 与本包 WBC 使用的厂商 `body_control` 争用同一个 EtherCAT 主站 |
| `body_control`、`joystick`、`real_wbc.node` 以同一用户运行 | 现场用 FastDDS 共享内存时，跨用户曾导致收不到话题。既有现场以 root 运行 |
| 操作前将手柄 E、F、G、H 四路开关置于中位 | `F == -1.0` 会禁用控制。其余非中位状态也会影响 D 和 WBC 接入条件 |

### 1.1 上传部署包并校验

在部署电脑上进入归档所在目录，把 `ROBOT` 改为本体板的登录地址，再上传归档和随附的校验文件。

```bash
ROBOT='ubuntu@robot-host'
ARCHIVE=Dex-WBC-Locomotion-Sim-31axis-NewPD-100K.tar.zst
scp "$ARCHIVE" "$ROBOT:/home/ubuntu/"
if [[ -f "$ARCHIVE.sha256" ]]; then
    scp "$ARCHIVE.sha256" "$ROBOT:/home/ubuntu/"
fi
ssh "$ROBOT"
```

在本体板上执行。以下示例使用发行归档的文件名和顶层目录，目标目录已存在时结束本次解包。

```bash
(
    set -e
    cd /home/ubuntu
    BUNDLE=Dex-WBC-Locomotion-Sim-31axis-NewPD-100K
    ARCHIVE="$BUNDLE.tar.zst"
    if [[ -e "$BUNDLE" || -L "$BUNDLE" ]]; then
        printf '%s\n' "目标目录已存在 $BUNDLE" >&2
        exit 1
    fi
    if [[ -f "$ARCHIVE.sha256" ]]; then
        sha256sum --quiet -c "$ARCHIVE.sha256"
    fi
    tar --zstd -xf "$ARCHIVE"
    cd "$BUNDLE"
    sha256sum --quiet -c SHA256SUMS
    test -x ./run_real.sh
    printf '%s\n' 'Package verified.'
)
```

确认看到 `Package verified.` 再继续。使用现场自制的 `.tar.gz` 时，将 `ARCHIVE`、`BUNDLE` 改为实际文件名和顶层目录，并用 `tar -xzf "$ARCHIVE"` 解包。也可上传已展开的完整目录，再在包根目录运行 `sha256sum --quiet -c SHA256SUMS` 和 `test -x ./run_real.sh`。从 Git 工作区制包时，确认 `bundle/model.mjb` 和 `packages/model-100000.mjb.zst` 已取回为完整的 Git LFS 文件。 [发布文件清单](../release/README.md)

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
- 第 3.4 节用 `systemctl stop proc_manager.service` 停止整个服务。只结束运控进程会触发自动重启。
- 服务处于 `failed` 或 `deactivating` 时，先查 `systemctl status proc_manager.service` 和 `journalctl -u proc_manager.service`。确认单元为 `inactive` 且运控进程已退出后再接管。

### 2.4 启动顺序

两种 `--fault-mode` 共用全栈启动预检。`real.launch.py` 检查旧运控和已有的话题端点，再启动厂商 `body_control` 和 `joystick`。参与测试的各组电机、IMU 和手柄反馈到达后启动 NewPD。约 30 秒未收到所需反馈时，launch 报出缺失话题并退出。加 `--publish` 时还会检查参与测试的电机命令订阅端。默认接入腿、腰、头、臂四组。固定头部的专项测试只接入腿、腰、臂，见第 3.5 节。运行期如何处理故障见第 4.1 节。

分开调试时，先手动完成第 3.3 节的预检和第 3.4 节的控制权检查。再在厂商环境中运行 `ros2 launch body_control body_control.launch.py` 和 `ros2 launch joystick joystick.launch.py`。确认设备就绪和 `/sbus_data` 有反馈后，用 `./run_real.sh --controller-only --config "$ROBOT_CONFIG"` 启动 NewPD。三个节点使用同一账号和 ROS 域。

### 2.5 副作用与已知边界

- 停止 `proc_manager` 会一并停止其托管的电源板监控、音频、OTA 与云服务。调试期间可接受，长期运行需另行安排。
- 实测边界：若仅执行 `systemctl start proc_manager` 而 `xmigcs` 尚未真正激活，`body_control` 仍持有 EtherCAT 主站，`/leg/status` 保持稳定，两套控制可短暂共存；一旦 `xmigcs` 被激活并占用 `enp4s0`，冲突即发生。因此仍应先停止运控，再启动本包 WBC。

### 2.6 恢复厂商运控

调试结束需要把控制权交回厂商运控时，按以下顺序操作：

1. 摇杆归中，等机器人稳定收步。现场人员确认机器人已有可靠支撑后，在启动终端按 **Ctrl+C**。
2. 确认 `real_wbc.node`、`joystick` 和 `body_control` 都已退出，EtherCAT 主站已释放。使用 `--controller-only` 时，分别退出手动启动的厂商节点。
3. 重新启动原厂服务并确认状态。
4. 按厂商流程恢复 `robot_control`。历史现场记录里，恢复后还需按手柄 A 或通过 APP 启动厂商 `robot_control`，以现场固件的操作说明为准。

```bash
sudo systemctl start proc_manager.service
systemctl status proc_manager.service --no-pager
```

## 3. 准备 Jazzy 环境并预检

`install.sh` 和随包离线 wheel 供 **Python 3.11 仿真**使用。真机与 shadow 使用 **Jazzy 的 CPython 3.12**，并从厂商工作区加载 ROS 消息。真机依赖清单固定使用 MuJoCo **3.11.0** 读取 100K MJB。Dex-RL 自身的 `Deploy_Tienkung/requirements_24.txt` 固定为 3.8.0，应使用本包的真机清单建立独立环境。

### 3.1 加载 ROS 和 XOS

在机器人上用运行节点的账号准备环境。若现场的厂商节点需要 root，先执行 `sudo -i`。示例使用 ROS 域 `0`，启动和诊断终端须使用同一个账号、同一 ROS 域。新开终端或切换用户后，重新加载环境。

```bash
cd /home/ubuntu/Dex-WBC-Locomotion-Sim-31axis-NewPD-100K
export DEX_WBC_XOS_SETUP=/home/ubuntu/xos/setup.bash
source /opt/ros/jazzy/setup.bash
source "$DEX_WBC_XOS_SETUP"
export ROS_DOMAIN_ID=0
export ROS_HOME=/home/ubuntu
export DRIVER_ROOT="$PWD/Dex-RL-31axis"
export ROBOT_CONFIG=/home/ubuntu/robot_config/dex31_calibrated.yaml
export DEX_WBC_REAL_PYTHON="$PWD/.venv-real/bin/python"
```

把包目录、`ROBOT_CONFIG` 和 ROS 域改为现场实参。XOS 的入口也可能是 `/home/ubuntu/xos/install/setup.bash`。启动默认选择随包驱动，也可用 `--dex-rl-root` 指定包含 `Deploy_Tienkung/` 的其他根目录。 [随包驱动](../Dex-RL-31axis/Deploy_Tienkung/README.md) · [驱动关键文件校验](../release/provenance.json)

已核对的厂商 XOS 26.08.10 启动文件从 `$ROS_HOME/data/param/body_hw_config.yaml` 读取硬件配置。`ROS_HOME` 未设置或为空时，厂商启动文件默认使用 `/home/ubuntu`。如果本机的配置基目录不同，把 `ROS_HOME` 改为实际目录，并以本机安装的 `body_control.launch.py` 为准。

### 3.2 安装真机依赖并核对标定

```bash
/usr/bin/python3.12 -m venv --system-site-packages .venv-real
"$DEX_WBC_REAL_PYTHON" -m pip install -r real_wbc/requirements.txt \
  "$DRIVER_ROOT/Deploy_Tienkung/lib/24/sptlib_python-0.1.0-cp312-cp312-linux_x86_64.whl"
"$DEX_WBC_REAL_PYTHON" -m pip check
```

已有兼容真机虚拟环境时，可直接把 `DEX_WBC_REAL_PYTHON` 指向它的解释器。缺少 venv 模块时，可用本机软件源安装 `python3.12-venv`。离线安装时，提前备齐适用于 Ubuntu 24.04 x86_64 和 CPython 3.12 的依赖 wheel，在 `pip install` 命令中加 `--no-index --find-links /实际/wheelhouse/路径`。

```bash
ros2 pkg prefix body_control
ros2 pkg prefix joystick
ros2 pkg prefix bodyctrl_msgs
test -r "$ROS_HOME/data/param/body_hw_config.yaml"
test -r "$ROBOT_CONFIG"
```

三个 ROS 包应可定位，厂商硬件配置和本机 31 轴标定文件都应可读。优先使用 XOS 提供的 `bodyctrl_msgs`。如果确实缺失，经厂商确认兼容后可用随包的 `Deploy_Tienkung/lib/24/ros-jazzy-bodyctrl-msgs_0.0.0-0noble_amd64.deb` 补齐，再重新加载 ROS 和 XOS。

现场标定文件可从配套驱动的 `Deploy_Tienkung/config/dex_config_real.yaml` 模板复制，再填写本机标定值。启动和预检使用以下配置要求。 [配置检查代码](node.py#L90-L143)

- 顶层字段为 `sim: false`、`dt: 0.01`、`motor_num: 31`。
- `robot_interface.zero_pos` 和 `robot_interface.ct_scale` 各含 31 个有限值，`ct_scale` 全部为正数，即使选择 `sdk` 也须保留。`joint_limits` 提供每轴有限的 `min` 和 `max`，且 `min < max`。`clip_actions` 为布尔值，`xsense_data_roll_offset` 为有限数值，并保留模板中的各组控制模式列表和电机启用设置。
- `joystick` 保留各方向速度上限、偏置以及最大、初始和最小高度。各字段须为有限值，速度上限非负，高度满足 `0 < min_height ≤ initial_height ≤ max_height`。

核对参与测试的各组实际反馈，确认轴向、编码器零位、单圈角度约定、脚踝 SPT 变换及固件消息格式。完整 31 轴测试还要核对 `/head/status` 的 ID 1 和 2。`damping` 档会将跨越归一化的 ±π 后超过 π 的反馈跳变视为异常。

反馈力矩按电流乘 `ct_scale` 再乘电机方向计算。预检和启动使用同一参数选择换算系数。

| 参数 | 系数来源 |
| --- | --- |
| `--ct-scale-profile sdk`（默认） | DEX SDK 260814 的 31 轴规格。头 yaw、pitch 为 2.16 N·m/A，双臂 J5–J7 为 1.70 N·m/A。 |
| `--ct-scale-profile legacy` | 原 Dex-RL-31axis 驱动完整 31 轴系数。 |
| `--ct-scale-profile config` | 当前 YAML 的 `robot_interface.ct_scale`，用于现场有独立扭矩标定的情况。 |

`--config` 指定现场 YAML 时，默认仍用 `sdk` 换算。启动日志会打印所选档位。SDK 的电流口径及反馈力矩精度待真机确认。 [两套系数与 CAN ID](torque_scale.py)

### 3.3 离线预检

全栈启动会自动预检。首次部署时，可在释放原厂控制权前单独运行一次。预检检查 Python 与 Jazzy、ROS 消息类型支持、SPT 解算器、31 轴映射、STOP/ZERO 配置及 100K 模型回放，期间不启动 ROS 控制节点。

```bash
PYTHONNOUSERSITE=1 "$DEX_WBC_REAL_PYTHON" -m real_wbc.check_env \
    --dex-rl-root "$DRIVER_ROOT" --config "$ROBOT_CONFIG"
```

核对输出包含 `"iteration": 100000`、`"physical_joints": 31`，以及预检的 `verified` 提示。编码器零位与轴向仍以本机实测为准。后续 shadow 和带电启动用同一份标定。如果更改 `--ct-scale-profile` 或 `--dex-rl-root`，在预检和启动时传入相同选项。

### 3.4 释放控制权并验证 shadow

现场人员先确认机器人有可靠支撑，清空测试区域并安排急停值守。退出前一次启动的 NewPD 和厂商硬件节点后，停止原厂运控服务。

```bash
sudo systemctl stop proc_manager.service
systemctl show proc_manager.service -p LoadState -p ActiveState
pgrep -ax 'xmigcs|robot_control'
```

看到 `LoadState=loaded`、`ActiveState=inactive` 且 `pgrep` 无输出后，从包根目录启动 shadow。

```bash
./run_real.sh --config "$ROBOT_CONFIG"
```

1. 确认日志出现 `Shadow mode: motor publication disabled`。本节点不向电机下发命令。
2. 手柄 E/F/G/H 四路开关和摇杆归中，短按 D。看到 `Entered ZERO` 表示首轮反馈校验与计算完成。继续观察参与测试的电机、IMU 和手柄反馈是否稳定。
3. 必要时在同账号、同 ROS 域的诊断终端核对 `/leg/status`、`/waist/status`、`/arm/status`、`/imu/status` 和 `/sbus_data`。完整 31 轴测试还需核对 `/head/status`。例如用 `ros2 topic info -v /leg/status` 查看端点。
4. 验证通过后，在启动终端按 **Ctrl+C**。确认 NewPD、`body_control` 和 `joystick` 已全部退出，再执行第 4 节。

### 3.5 头部固定时测试其余 29 轴

`--disable-head YAW_RAD PITCH_RAD` 跳过头部电机收发。两个值依次填写头部偏航、俯仰在**关节坐标系**中的实测固定角度，单位为 rad。两轴实际固定在标定零位时可用下例。单独执行第 3.3 节预检时，传入同样的两个角度。

```bash
./run_real.sh --disable-head 0.0 0.0 --config "$ROBOT_CONFIG"
```

该参数只控制 NewPD 的收发。带电测试前，在硬件侧确认头部已独立禁能、可靠固定，并确认启动 XOS 后头部仍保持禁能。先按上述命令验证 shadow，再用同一份本机 31 轴标定、固定角度和故障处理模式显式加 `--publish`。已启动厂商节点时可同时加 `--controller-only`。

头部固定测试等待腿、腰、臂、IMU 和手柄反馈。带电时，ZERO、STOP、WBC 和故障阻尼的命令目标均为腿、腰、臂。策略仍使用 31 维，头部反馈位置和目标取实测固定角度，反馈速度取零，动作历史中的头部项与固定角度对应。结果记录为固定头部条件下的 29 轴专项测试。

带电测试运行中发现外部 `/head/cmd_ctrl` 发布者时，`reference` 结束控制节点且不补发阻尼，`damping` 进入故障阻尼处理。两种模式均由现场核实头部硬件禁能和固定状态。

## 4. 接管与操作顺序

确认 shadow 已通过、本机标定已核对、原厂运控已退出且现场防坠和急停值守已就绪后，用同一环境、标定和故障处理模式启动带电模式。以下命令使用默认的 `reference`。选择 `damping` 时，shadow 和带电启动均加 `--fault-mode damping`。

```bash
./run_real.sh --config "$ROBOT_CONFIG" --publish
```

确认日志出现 `Motor publication enabled`，并查看 `Fault mode: reference` 或 `Fault mode: damping` 是否符合本次验收。首次在空手平地验收时，从单方向低速、短距离开始。

| 验收步骤 | 操作和通过条件 |
| --- | --- |
| **D 回零** | 摇杆和 E/F/G/H 归中，短按 D。确认 `Entered ZERO`，等待 100K Q0 插值完成和姿态稳定。使用默认插值参数时约需 9 秒，以实际就绪条件为准。 |
| **B 接入 WBC** | 确认双脚平稳承重并保留防坠。松开 D，保持摇杆归中，短按 B。看到 `Entered WBC` 后继续归中，等待约 0.30 s 的姿态过渡完成并确认姿态稳定。 |
| **低速走停** | 小幅推动一个方向，确认动作方向与指令一致。摇杆回中后，确认机器人收步并恢复稳定站立。 |
| **C 锁姿** | 姿态稳定、反馈正常时短按 C，确认进入 STOP 并保持实测姿态。验收时保持手柄启用。 |

B 是默认接入键，需兼容原 A 键时可加 `--walk-button a`。验收中的异常动作或持续反馈故障按现场急停和防坠流程处置。

- **冷启动**：节点要收到一次 `gotoZERO` 才开始控制周期，因此启动后先按 D。此时先按 C 不会下发锁存指令，也不会产生其他动作。
- **WBC 行走就绪**要求进入 `WALKAMP` 后收到一次零速度摇杆指令，并完成 30 个 100 Hz 周期的姿态过渡。`Entered WBC` 日志表示状态已进入。若进入后未曾归中，归中一次即可满足零指令条件。过渡完成后再推杆，或发送 ROS 速度。
- **F = `axes[7]`**。`-1.0` 的处理取决于所选故障模式，见第 4.1 节。F 在 `1.0` 时同样属于离中位。
- **E/F/G/H（`axes[4]` / `[7]` / `[5]` / `[6]`）**。任一路离中位都会禁止正常的 D 回零和 B 接入，也会屏蔽新的行走速度输入。
- **摇杆回零**后仍在 `WALKAMP`，由规划器收步。正常控制中，按 **C** 切到 STOP，直接锁存实测姿态。F 禁用时见第 4.1 节。重复按 C 保持原锁存姿态。
- **锁姿增益**采用 `bundle/contract.json` 的 31 轴 Kp/Kd，与 NewPD 仿真按 C、真机 ZERO 和 WBC 相同。NewPD 先加载随包的 31 轴 `stop.yaml`，再用契约值覆盖 STOP 的增益。真机脚踝仍经串并联换算。
- **ZERO 就绪**要求插值完成，参与测试的关节最大位置误差 ≤ 0.10 rad、最大速度 ≤ 0.20 rad/s，并连续满足 0.20 s。`damping` 档另要求参与测试的各组电机及 IMU 的反馈年龄均 ≤ 0.10 s。就绪前触发接入需松开按键后重按。若 `zero.yaml` 使用默认 `interp_step=0.001`、`interp_max=0.9`，100 Hz 下插值约 9 s。
- **位置限位**由 100K 策略运行时对全部 31 轴的串联关节位置目标实施。Dex-RL 驱动在完成零位、轴向和脚踝转换后，按本机配置的 `clip_actions` 决定是否在电机坐标下额外限幅。该开关和标定由现场配置提供。

### 4.1 真机故障处理模式

`reference` 模式参考本地国创 `Deploy_Tienkung-3.0` 29 轴包的上层运控行为，并使用 NewPD 的 31 轴模型、控制和按键。`damping` 模式采用 NewPD `6f7ef34` 的故障阻尼处理。两档的全栈预检见第 2.4 节。

| 运行情形 | `--fault-mode reference`（默认） | `--fault-mode damping` |
| --- | --- | --- |
| 首轮反馈和运行中断流 | D 后等待 IMU 和参与测试的各组电机都有首帧。进入控制周期后继续使用各组最新收到的报文，断流时复用末帧。 | 缺少反馈或距上次收包超过 0.5 s 时进入故障处理。若报文时间戳非零，也检查时间戳格式、是否在未来及报文年龄是否超过 0.5 s。 |
| 电机及 IMU 报文 | 电机按已知 ID 增量更新。踝部换算和策略要求有效输入输出。 | 检查各组电机 ID 完整性、固件错误码、数值和位置跳变，并检查 IMU 数值。 |
| SBUS 手柄失联和 F 禁用 | 通过轴校验的报文按到达顺序使用。失联后保留最后一帧手柄控制，F 禁用时保留上次摇杆速度，C 仍可锁姿。 | 检查有效手柄帧的时效和顺序。0.30 s 未收到新鲜手柄反馈或 F 禁用会撤销 WBC 并触发阻尼。 |
| C 锁姿 | 用 NewPD 增益锁存实测姿态。 | 控制健康、手柄启用时，同样用 NewPD 增益锁存实测姿态。 |
| 踝部 SPT 和 ONNX | SPT 以形状正确且有限的返回数组继续计算，单独的失败标志不拦截。ONNX 推理异常或返回动作无效时会告警并复用动作缓冲区，首轮推理成功前的动作残差为零。控制计算出现未处理异常时结束节点。 | SPT 转换失败、输入输出校验失败及其他已捕获的控制异常进入故障处理。 |
| ROS 命令端点和节点退出 | 现场负责命令端独占。固定头部测试检查外部头部命令发布者。运行期和退出不发送额外的故障阻尼命令。 | 检测参与测试的各组命令端点。存在竞争发布者时停止下发。启用 `--publish`、已接管或尝试发包且命令端独占时，故障路径尝试发送 `Kp=0/Kd=1`。退出时 ROS 上下文有效才会按同样条件尝试发一次。 |

两档启动后都先接收有效手柄帧，再用 D 进入 ZERO。`reference` 断流后可能继续执行最后的非零摇杆指令。`damping` 锁存故障后，等参与测试的各组电机和 IMU 反馈均满足 0.10 s 时效，再按 D 进入 ZERO，待就绪后按接入键。两档采用第 6 节的 `/wbc/cmd_vel` 授权条件，手柄超出该接口的时效门槛时撤销此前的外部速度。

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

按第 4 节完成 WBC 姿态过渡和摇杆归中后，手柄启用、处于允许行走的开关位置且具有 0.30 s 内的有效反馈时，节点才采用 `/wbc/cmd_vel` 上的 `geometry_msgs/msg/Twist`。`reference` 按本机收到手柄帧的时间计时。就绪前收到的速度会丢弃，就绪后重新发送。

| 字段 | 速度范围 |
| --- | --- |
| `linear.x` 前后 | −0.30 至 0.40 m/s |
| `linear.y` 横移 | ±0.30 m/s |
| `angular.z` 偏航 | ±0.45 rad/s |

ROS 速度取有限值并按上表的全局范围限幅。现场 `joystick` 上限和 0.05 档位仅用于摇杆。新鲜 ROS 速度优先，最后一条消息收到 0.5 s 后回到手柄速度。需要在回落后保持站立时，将摇杆归中。STOP、ZERO、禁用及故障都会清掉此前的 ROS 速度。旧现场工具 `wbc_move.py` 可选，现场也可直接通过该话题发送所需的速度。

## 7. 常见问题

| 现象 | 排查方向 |
| --- | --- |
| 部署包校验失败 | 核对版本、解包层级、Git LFS 实体文件和启动脚本权限，修正后重新执行第 1.1 节的校验 |
| `body_control` 报硬件 YAML 缺失 | 核对 `ROS_HOME` 指向厂商硬件配置所在的基目录，确认 `data/param/body_hw_config.yaml` 可读 |
| `body_control` 初始化失败，或 `/leg/status` 反馈间断 | 核对 `proc_manager.service` 为 `inactive`，`xmigcs` 和 `robot_control` 已退出 |
| 停止运控约 30 s 后控制权又被夺回 | 本机观察到的现象：只结束了进程而未停服务，改用 `systemctl stop proc_manager` |
| `proc_manager.service` 为 `failed` 或停在 `deactivating` | 用 `systemctl status proc_manager.service` 和 `journalctl -u proc_manager.service` 查看原因，确认状态恢复为 `inactive` 后再接管 |
| 话题收不到数据或手柄无响应 | 确认账号和 `ROS_DOMAIN_ID` 一致，用 `ros2 topic info -v <话题>` 定位发布或订阅端。现场跨用户曾导致共享内存不通 |
| 单按 B 无法进入行走 | 确认接入键参数、31 轴驱动版本、开关中位及 ZERO 就绪。若已进入 WBC，先归中并等姿态过渡结束 |
| 按 D、B 无反应 | 检查 E、F、G、H 四路开关是否都处于中位（`axes[4]` / `[7]` / `[5]` / `[6]`） |
| `damping` 日志 `Another ROS node is publishing on the Dex-RL motor command topics` | 仍有其他节点在发布 `/leg` `/waist` `/head` `/arm` 的 `cmd_ctrl`，先停止该节点 |
| 日志 `ZERO is not ready.` | 松开接入键，等待插值完成和姿态稳定后再按。各档就绪判据见第 4 节 |
| `reference` 日志 `ONNX inference failed, reusing the buffered action` | 策略复用了动作缓冲区，记录日志中的推理异常和当时的反馈 |
| 启动时报 PyYAML、ROS 消息或 SPT 导入错误 | 用第 3 节的 Jazzy Python 3.12 环境重新预检 |
| 报 `Set config to the robot-specific 31-axis calibration` | 核对本机标定路径和可读性，在预检、shadow 和带电启动时显式传入同一个 `--config` |
| 启动报 `Dex-RL motor count differs from the WBC contract` | 按第 3 节核对 `--dex-rl-root`、`body_id_map` 和现场 YAML |
| 启动报 `Reference fault mode requires a driver with 31-axis reference feedback support` | 使用随包驱动，或核实 `--dex-rl-root` 指定的外部驱动支持 31 轴参考反馈方式 |
| 带 `--publish` 启动时报缺少电机命令发布端 | 确认配套驱动为参与测试的各组建立发布端。固定头部时参与的是腿、腰、臂 |
| 固定头部测试时报有外部头部命令发布者 | 用 `ros2 topic info -v /head/cmd_ctrl` 定位该节点，并核对头部物理约束和禁能状态 |
| `damping` 带 `--publish` 运行时报 `Missing motor command subscribers` | 检查厂商 `body_control` 是否已就绪，并确认参与测试的各组命令话题的订阅与 `ROS_DOMAIN_ID` |

## 8. 现场验收范围

本手册包含 `1817b16` 的现场部署步骤和当前版本的验收条件。每台机器的实际通过项以对应的现场记录为准。验收记录包含机器人序列号、XOS 或固件版本、部署提交、标定 YAML 路径和 SHA-256、`ct_scale` 档位、`--fault-mode` 档位、预检日志和启动日志。启动时 launch 会打印日志目录。

按实际结果记录 shadow 反馈、吊挂回零、WBC 接入、低速走停、C 锁姿和故障恢复。固定头部的专项测试记录禁能状态和两个实测角度。测试时保留现场报文，注明项目是已通过、未通过还是未测。

[离线预检](check_env.py) · [真机依赖](requirements.txt) · [控制契约](../bundle/contract.json) · [发布记录](../release/provenance.json)

---

Ciallo～(∠・ω< )⌒☆！ **Powered by Loong**
📬 Contact: [luckylhf@126.com](mailto:luckylhf@126.com)
