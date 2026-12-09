# Dex-WBC-Locomotion-Sim-31axis-NewPD

本包提供 31 轴 Dex 机器人 **100K 空手平地站走**。可用键盘或 ROS 2 遥控面板操作 MuJoCo。随包提供 Loong 100,000 轮 EMA 策略、机器人模型、控制参数和原生仿真依赖。抱箱仿真、地形预览和真机接口可用于试验。

## 安装与启动

原生仿真使用 CPython 3.11 和 MuJoCo 3.11.0，支持 macOS 14 及以上的 Apple Silicon 和 Linux x86_64。解包需有 `tar` 和 `zstd`。从压缩包和同名校验文件所在目录执行以下命令。Linux 可用 `sha256sum -c` 代替 `shasum -a 256 -c`。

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
| 调前后速度 | **W / S** |
| 调左右横移速度 | **A / D** |
| 调左右转向速度 | **Q / E** |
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

两个终端默认使用本机 ROS 域 148。若设置 `ROS_DOMAIN_ID`，两个终端使用同一值。勾选 **D 挂绳**，取消 D 后勾选 **A 脱绳**，站稳后再调滑杆。滑杆回零或勾选 **F** 会收步停车。**C** 保持按下时的关节姿态，机器人仍受重力影响。恢复行走时先点「松开按键」，再按 **D → 取消 D → A**。

## 试验功能

| 功能 | 使用方法与范围 |
| --- | --- |
| 抱箱仿真 | `./run.sh carry --preset empty` 打开空箱试验，另外可选 `1kg` 或 `transfer-10kg`。按 **G** 切换抓握，**P** 查看估重。10 kg 接重收稳和停车漂移尚未达标。 |
| 地形预览 | `./run.sh terrain-view --scene piles` 查看梅花桩。另有 `rough-tiles`、`stairs`、`ramps` 场景，已核验场景装配，通行能力待验证。 |
| 真机空手接口 | 需要现场 ROS 2 Jazzy、Python 3.12、31 轴 Dex-RL 驱动、消息工作区、SPT 踝解算器和本机标定配置。接口已完成离线检查，带电站走已测试通过。 |

真机接口可在加载 ROS 和消息工作区后运行 `./run_real.sh --dex-rl-root "$DRIVER_ROOT" --config "$ROBOT_CONFIG"`。两个变量分别指向现场 Dex-RL 驱动根目录和 31 电机配置文件。默认只读取反馈和计算命令。真机的 **D** 使用 100K Q0 回零，接入时沿用同一组 100K Kp/Kd（包内接入键为 **A**，现场版为 **B**，见下）。[控制契约](bundle/contract.json)

## 真机部署

接管前必须先停厂商运控 `proc_manager`（EtherCAT 主站互斥），三个进程需同一用户运行；现场版接入键已由 A 改为 B，并新增 `/wbc/cmd_vel` 速度接口。完整流程、按键改动、排障表和与包内代码的差异见 [真机部署说明](real_wbc/REAL_ROBOT_DEPLOY.md)。

[发布文件与标定入口](release/README.md) · [模型资产说明](bundle/robot_assets/CHANGES.md) · [第三方声明](licenses/Dex-BlinkMimic-THIRD_PARTY_NOTICES.md) · [真机部署说明](real_wbc/REAL_ROBOT_DEPLOY.md)

---

Ciallo～(∠・ω< )⌒☆！ **Powered by Loong**
📬 Contact: [luckylhf@126.com](mailto:luckylhf@126.com)

