# Dex-WBC-Locomotion-Sim-31axis-NewPD

用 Loong 100K EMA 策略在 MuJoCo 中测试 31 轴 Dex 的空手平地站立、行走和转向。**想直接试复合动作，打开原生窗口，依次点按 W、A、Q，按空格收步。** 原生窗口启动后自动站立。Q0Stand V3 采用 C 方案，目标为躯干前倾约 2°、重心投影居中、双膝角度基本一致。

| 想做什么 | 入口 | 操作要点 |
| --- | --- | --- |
| 键盘试走 | [原生 MuJoCo](#原生-mujoco) | A 左移，D 右移，C 或空格收步 |
| 模拟挂绳与接管 | [ROS 2 仿真](#ros-2-仿真) | D 挂绳，取消 D 后按 A 脱绳，C 锁姿 |
| 查看站姿与验证结果 | [标定说明](release/README.md) · [V3 闭环复验](release/Q0Stand-V3.md) | 区分 Q0、规划参考和实际关节反馈 |
| 找真机程序 | [部署范围](Dex-RL-31axis/Deploy_Tienkung/deploy.md) | 公开仓库和仿真包不含真机驱动及启动脚本 |

## 安装与校验

原生仿真使用 CPython 3.11 和 MuJoCo 3.11.0，支持 macOS 14 及以上的 Apple Silicon，以及 glibc 2.28 及以上的 Linux x86_64。先安装 Git LFS 和 `zstd`。从 Git 获取代码时执行以下命令，已有完整解压目录可直接进入包根目录。

```bash
git lfs install
git clone https://github.com/luckylhf/Dex-WBC-Locomotion-Sim-31axis-NewPD.git
cd Dex-WBC-Locomotion-Sim-31axis-NewPD
git lfs pull
```

确认 `bundle/model.mjb` 和 `packages/model-100000.mjb.zst` 已下载完整。下文命令均从包根目录运行。若需指定 Python 3.11，先将 `NEWPD_BOOTSTRAP_PYTHON` 设为解释器绝对路径。

```bash
./install.sh
./run.sh verify
```

`verify` 校验文件清单，并用 64 帧固定反馈核对策略输出。需要恢复配套的 MJB 时运行 `./run.sh compile`。检查版本时，在 [发布记录](release/provenance.json) 查看 `stand_v3`，在[全向标定](realtime/omni_calibration.json)查看 `bare_stand`。若只有 `stand_v2`，请对照 [V2 记录](release/Q0Stand-V2.md)。

## 原生 MuJoCo

```bash
./run.sh keyboard --out out/keyboard-01
```

点击仿真窗口使其获得焦点。每次点按只调整一个分量，**松键后保持当前指令**。以机器人自身为准，前进、向左横移和向左转为正。每次记录请换用新输出目录。

| 按键 | 功能 | 档位或范围 |
| --- | --- | --- |
| W / S 或 ↑ / ↓ | 前进 / 后退 | 从零起步为 ±0.10 m/s，之后每档 0.05 m/s，范围 −0.30 至 +0.40 m/s |
| A / D 或 ← / → | 左移 / 右移 | 每档 0.05 m/s，范围 ±0.30 m/s |
| Q / E | 左转 / 右转 | 每档 0.15 rad/s，范围 ±0.45 rad/s |
| 1 / 2 / 3 / 4 | 直接选前进速度 | 0.10 / 0.20 / 0.30 / 0.40 m/s，保留横移和转向 |
| 空格 / C / 0 | 三个分量同时归零 | 规划器收步后站立 |
| R | 重置仿真 | 回到规划器首帧，清零速度 |
| P / F / Esc | 输出状态 / 保存记录 / 退出 | P 的输出见启动终端 |

### 复合动作与收步

静站时点按 **W** 前进，再按 **A** 加入左移，再按 **Q** 加入左转。此时窗口 `cmd` 应为 `(+0.10, +0.05, +0.15)`，单位依次为 m/s、m/s、rad/s。此例按一次 **E** 可取消左转，前进与左移继续。按 **空格** 全部归零。

如需重复同一段操作，在无窗口模式运行下面的 60 秒测试。第 6、9、12 秒依次加入三个分量，第 22 秒收步。`--script` 仅用于 `--headless`，每个时间点填写完整的 `vx/vy/wz`，省略的尾部分量按零处理。

```bash
./run.sh keyboard --headless --duration 60 --script '6:0.10,9:0.10/0.05,12:0.10/0.05/0.15,22:0' --out out/waq-01
```

| 观察项 | 读法 |
| --- | --- |
| `cmd`、`stage`、`heading` | 请求速度、当前规划阶段、规划航向。下达零指令后，规划器可能仍在收步 |
| `pelvis`、`pitch`、`roll` | 骨盆高度、躯干俯仰和横滚。躯干取 `waist_pitch_link` |
| `ground contacts` | 非足部触地的累计物理子步数。显示 0 时，脚底仍可正常承重 |
| `run.json` | 查看指令时刻、帧数、重置与异常触地。`completed: true` 表示运行未触发失败条件，速度误差和站姿还需另查 |
| `commands.npz`、`rollout.trajectory.npz` | 前者的 `requested` 为请求速度，后者的 `qpos` 为仿真状态，`joint_targets` 为关节指令 |

`./run.sh live out/live-01` 用于前进演示，`./run.sh omni out/omni-01` 用于六方向单项演示。要测试多轴同时输入，请用上面的 `keyboard` 入口。

## ROS 2 仿真

仿真面板使用 Ubuntu 22.04、ROS 2 Humble 和系统 Python 3.10。准备 colcon、CMake、Humble 消息构建工具、`sensor_msgs` 和 Tk。先安装原生环境，WBC 子进程默认使用其中的 Python 3.11。

```bash
./ros_sim/run.sh build                         # 首次构建消息
./ros_sim/run.sh --viewer --out out/ros-01     # 终端一
./ros_sim/run.sh teleop                        # 同一台机器的终端二
```

脚本启用 `ROS_LOCALHOST_ONLY=1`，默认 `ROS_DOMAIN_ID=148`。两个终端使用同一域。`DEX_ROS_SETUP` 和 `DEX_ROS_PYTHON` 指定 ROS 环境与解释器，`NEWPD_WBC_PYTHON` 指定 WBC 解释器。

1. 滑杆回零，确认 F 已解除。勾选 **D 挂绳**，仿真复位到准备姿态。取消 D 后再勾选 **A 脱绳**。关节目标过渡约 0.30 秒，模拟吊绳在约 0.8 秒内卸载。等站稳后调滑杆。
2. 平移每档 0.05 m/s，前后范围 −0.30 至 +0.40 m/s，横移范围 ±0.30 m/s。转向每档 0.05 rad/s，范围 ±0.45 rad/s。三个滑杆可以组合，点「滑杆回零」收步。
3. **F 暂停**暂时将速度置零，解除后会恢复当前滑杆值。要继续站立，先将滑杆回零再解除 F。
4. **C 锁姿**锁存当前关节姿态，重力仍然生效。从 C 恢复时，点「松开按键」清除 A、C、D，另行将滑杆回零并解除 F，再执行第 1 步。

## 验证范围与试验功能

- [Q0Stand V3](release/Q0Stand-V3.md) 的 20 组常规检查及两组三轴组合停车检查均通过。80 N 前后扰动下的最大踝位移比 [V2](release/Q0Stand-V2.md) 更大。原生键盘、ROS 面板和模拟接管的初始条件各有区别。
- [历史 30 档长测](verification/straight/RESULTS.md)保留逐档速度、横偏、换向和组合误差。该记录使用 V2 之前的全向标定。
- 抱箱可运行 `./run.sh carry --preset empty`，另有 `1kg` 和 `transfer-10kg`。按 **G** 切换抓握，**P** 查看估重。[10 kg 静站接重](verification/straight/RESULTS.md#10-kg-静站接重)未通过默认站姿的双脚保持判据，负重行走与停车漂移需另行评估。
- 地形预览可运行 `./run.sh terrain-view --scene piles`，另有 `rough-tiles`、`stairs`、`ramps`。已核验场景装配，通行能力待验证。

[模型资产说明](bundle/robot_assets/CHANGES.md) · [第三方声明](licenses/Dex-BlinkMimic-THIRD_PARTY_NOTICES.md)

**Powered by Loong** · [luckylhf@126.com](mailto:luckylhf@126.com)
