# Dex-WBC-Locomotion-Sim-31axis-NewPD

本包提供 31 轴 Dex 机器人 **100K 空手平地站走**。可用键盘或 ROS 2 遥控面板操作 MuJoCo。随包提供 Loong 100,000 轮 EMA 策略、机器人模型、控制参数和原生仿真依赖。抱箱仿真、地形预览和真机接口可用于试验。

## 安装与启动

原生仿真使用 CPython 3.11 和 MuJoCo 3.11.0，支持 macOS 14 及以上的 Apple Silicon，以及使用 glibc 2.28 及以上版本的 Linux x86_64。解包需有 `tar` 和 `zstd`。从压缩包和同名校验文件所在目录执行以下命令。Linux 可用 `sha256sum -c` 代替 `shasum -a 256 -c`。

```bash
shasum -a 256 -c Dex-WBC-Locomotion-Sim-31axis-NewPD-100K.tar.zst.sha256
zstd -dc Dex-WBC-Locomotion-Sim-31axis-NewPD-100K.tar.zst | tar -xf -
cd Dex-WBC-Locomotion-Sim-31axis-NewPD-100K
./install.sh
./run.sh verify
./run.sh keyboard --out out/keyboard-01
```

若 Python 3.11 的命令名或安装位置不同，可用 `NEWPD_BOOTSTRAP_PYTHON` 指定解释器绝对路径。以下命令均从包根目录运行，每次记录使用新输出目录。需要恢复随包的 MuJoCo 模型时可运行 `./run.sh compile`。

## 空手站走

MuJoCo 窗口打开后，机器人原地站立。速度只在收到操作指令后改变。平地规划器的骨盆参考高度为 **97.78 cm**。

| 操作 | 键位 |
| --- | --- |
| 调前后速度 | **W / S**，从零起调的首档为 ±0.10 m/s，后续每档 0.05 m/s，范围 −0.30 至 +0.40 m/s |
| 调左右横移速度 | **A / D**，每档 0.05 m/s，范围 ±0.30 m/s |
| 调左右转向速度 | **Q / E**，每档 0.15 rad/s，范围 ±0.45 rad/s |
| 直接选前进速度 | **1 / 2 / 3 / 4** 对应 **0.10 / 0.20 / 0.30 / 0.40 m/s** |
| 收步停车、复位、退出 | **空格**、**R**、**Esc** |

原生 MuJoCo 平地已验证前进、后退、左右横移和左右转向共 **30 个单项档位**，每档实际落脚 **108 次**。前进指令 **0.20 / 0.40 m/s** 的实测速度为 **0.1997 / 0.3996 m/s**。实测也覆盖升降档、换向、停车和组合指令，部分组合的速度分量超出容差。[六方向实测、直走横偏与组合指令范围](verification/straight/RESULTS.md)

### ROS 2 遥控面板

在 Ubuntu 22.04 上使用系统 ROS 2 Humble 和系统 Python 3.10，准备 colcon、CMake、Humble 消息构建工具、`sensor_msgs` 和 Tk。先完成本包的安装，再运行以下命令。

```bash
./ros_sim/run.sh build                         # 首次构建 ROS 消息
./ros_sim/run.sh --viewer --out out/ros-01      # 终端一，打开 MuJoCo
./ros_sim/run.sh teleop                        # 终端二，打开遥控面板
```

两个终端在同一台机器运行，脚本启用 `ROS_LOCALHOST_ONLY=1`。默认 ROS 域为 148。若设置 `ROS_DOMAIN_ID`，两个终端使用同一值。勾选 **D 挂绳**，取消 D 后勾选 **A 脱绳**，站稳后再调滑杆。

滑杆平移每档 0.05 m/s，前后范围 −0.30 至 +0.40 m/s，横移范围 ±0.30 m/s。转向每档 0.05 rad/s，范围 ±0.45 rad/s。滑杆回零会收步停车。勾选 **F 暂停**也会把速度指令暂时归零，同时保留滑杆值和行走接入状态。解除 F 会恢复滑杆当前的指令，若要保持站立，先点「滑杆回零」再解除。**C** 锁存按下时的关节姿态，机器人仍受重力影响。从 C 恢复行走时先点「松开按键」，再按 **D → 取消 D → A**。

## 试验功能

| 功能 | 使用方法与范围 |
| --- | --- |
| 抱箱仿真 | `./run.sh carry --preset empty` 打开空箱试验，另外可选 `1kg` 或 `transfer-10kg`。按 **G** 切换抓握，**P** 查看估重。默认 `transfer-10kg` 的 60 秒静站复验未通过双脚保持判据，负重行走和停车漂移需单独验收。 [静站接重结果](verification/straight/RESULTS.md#10-kg-静站接重) |
| 地形预览 | `./run.sh terrain-view --scene piles` 查看梅花桩。另有 `rough-tiles`、`stairs`、`ramps` 场景，已核验场景装配，通行能力待验证。 |

## 真机部署

真机使用 x86_64 Ubuntu 24.04、ROS 2 Jazzy、CPython 3.12 和 MuJoCo 3.11.0。先按部署说明准备真机 Python、厂商 XOS 和本机标定，并确认原厂运控已退出。从包根目录运行 `run_real.sh`，脚本会预检环境，启动厂商 `body_control` 和 `joystick`，收到反馈后用随包的 `Dex-RL-31axis/` 启动 NewPD。[真机环境准备](real_wbc/REAL_ROBOT_DEPLOY.md#3-准备-jazzy-环境并预检)

```bash
./run_real.sh --config "$ROBOT_CONFIG"
```

厂商节点已启动时，加 `--controller-only` 只启动 NewPD。真机反馈力矩默认使用 DEX SDK 的 31 轴扭矩系数。可加 `--ct-scale-profile legacy` 切回原驱动系数，或加 `--ct-scale-profile config` 使用现场 YAML 的 `ct_scale`。

头部已在硬件侧禁能并固定时，可用 `--disable-head YAW_RAD PITCH_RAD` 仅接入其余 29 轴，策略仍使用 31 轴契约。该选项支持两种故障处理模式。[头部固定测试](real_wbc/REAL_ROBOT_DEPLOY.md#35-头部固定时测试其余-29-轴)

默认以 shadow 模式启动。按 **D** 触发反馈校验和控制计算，电机命令发布保持关闭。按部署说明确认 EtherCAT 控制权和现场反馈后，退出 shadow，再加 `--publish` 重启。真机按 **D** 回到 100K Q0。ZERO 就绪后摇杆归中，默认按 **B** 接入 WBC，约 0.30 s 过渡结束后才接受行走速度。可通过 `--walk-button a` 选择 A。正常启用时按 **C** 锁存实测姿态。WBC 就绪后可用 `/wbc/cmd_vel`，0.5 s 未更新时回到手柄速度。真机 ZERO、C 和 WBC 共用控制契约的 31 轴增益。当前版本尚待真机验收。 [环境安装与接管流程](real_wbc/REAL_ROBOT_DEPLOY.md) · [控制契约](bundle/contract.json)

默认 `--fault-mode reference`，按国创参考运控的方式在运行中复用最后收到的反馈和手柄状态。加 `--fault-mode damping` 可启用 NewPD 的反馈超时和故障阻尼处理。两档的 C 键均使用 NewPD 的位置保持。 [真机故障处理模式](real_wbc/REAL_ROBOT_DEPLOY.md#41-真机故障处理模式)

[发布文件与标定入口](release/README.md) · [模型资产说明](bundle/robot_assets/CHANGES.md) · [第三方声明](licenses/Dex-BlinkMimic-THIRD_PARTY_NOTICES.md) · [真机部署说明](real_wbc/REAL_ROBOT_DEPLOY.md)

---

Ciallo～(∠・ω< )⌒☆！ **Powered by Loong**
📬 Contact: [luckylhf@126.com](mailto:luckylhf@126.com)

