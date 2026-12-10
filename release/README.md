# 100K 发布文件

| 文件 | 用途 |
| --- | --- |
| [calibration.json](calibration.json) | 空手前进标定，覆盖 0.10–0.40 m/s 共七档。 |
| [omni_calibration.json](../realtime/omni_calibration.json) | 空手后退、横移、转向标定。 |
| [contract.json](../bundle/contract.json) | 31 轴关节顺序、Q0、Kp/Kd 和动作缩放。真机按 D 回零以该文件的 Q0 为目标。 |
| [provenance.json](provenance.json) | 父项目提交、策略和模型来源、随包标定及配套真机驱动关键文件的校验值。 |
| [SHA256SUMS](../SHA256SUMS) | 当前 NewPD 发布快照的逐文件校验值。 |

空手平地仿真、ROS 遥控和真机空手接口读取同一组前进和全向标定。[空手平地验证](../verification/straight/RESULTS.md)

仓库和发行压缩包根目录均包含 `Dex-RL-31axis/`。`provenance.json` 中的驱动校验路径相对于 `Dex-RL-31axis/Deploy_Tienkung`，用于核对驱动关键文件。现场提供厂商 XOS 工作区和各机器人的标定 YAML。[随包驱动](../Dex-RL-31axis/Deploy_Tienkung/README.md) · [真机预检与启动](../real_wbc/REAL_ROBOT_DEPLOY.md#3-准备-jazzy-环境并预检)
