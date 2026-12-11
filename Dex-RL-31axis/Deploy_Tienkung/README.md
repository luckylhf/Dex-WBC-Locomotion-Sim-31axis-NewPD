# Dex-RL 31 轴 NewPD 配套驱动

本目录提供 NewPD 真机使用的 31 轴电机 ID 映射、反馈接口、手柄输入、STOP/ZERO 状态和 SPT 踝部解算器。控制策略、关节增益和启动入口由 NewPD 提供。厂商 `body_control`、`joystick` 和本机标定由现场提供。

从 NewPD 根目录准备 Ubuntu 24.04 / ROS 2 Jazzy 环境，将 `ROBOT_CONFIG` 指向现场的 31 轴标定文件，再运行 `./run_real.sh`。启动默认使用此目录中的驱动，随附的 `config/dex_config_real.yaml` 可作配置模板。[NewPD 真机预检与接管说明](../../real_wbc/REAL_ROBOT_DEPLOY.md)

`run_real.sh` 调用本目录的 `launch/real.launch.py`，等厂商节点反馈就绪后启动 NewPD shadow。厂商节点已启动时可加 `--controller-only`。按 D 校验反馈并计算控制目标。真机命令发布和控制权切换按 NewPD 的部署说明操作。真机回零为 D、默认接入为 B、正常启用时锁姿为 C。[NewPD 真机入口与按键](../../README.md#真机部署)

在头部已经硬件禁能并固定的现场，可在 NewPD 启动命令中用 `--disable-head YAW_RAD PITCH_RAD` 跳过头部驱动收发。两个角度填写现场实测的关节坐标，单位为 rad。[头部固定测试](../../real_wbc/REAL_ROBOT_DEPLOY.md#35-头部固定时测试其余-29-轴)

独立 `rl_control` 和旧版策略需要原生 29 轴 Dex-RL 部署包。从 NewPD 根目录运行 `./run.sh keyboard` 启动原生仿真。ROS 仿真先运行 `./ros_sim/run.sh build` 构建消息，再运行 `./ros_sim/run.sh --viewer --out out/ros-01`。真机入口为 `./run_real.sh`。[仿真与真机入口](../../README.md)

## 主要目录

- `FSM/` 保存状态机与状态定义。
- `policy/` 保存状态配置和原驱动策略文件。NewPD 复用 STOP 和 ZERO 接口。
- `common/` 保存机器人接口、数据与手柄输入。
- `config/` 保存 31 轴真机配置模板 `dex_config_real.yaml`。
- `lib/24/` 保存配套 Jazzy 消息包和 Python 3.12 SPT wheel。

## 许可证

见 [LICENSE.txt](LICENSE.txt)。
