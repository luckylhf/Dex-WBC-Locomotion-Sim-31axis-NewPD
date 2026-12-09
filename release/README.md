# 100K 发布文件

| 文件 | 用途 |
| --- | --- |
| [calibration.json](calibration.json) | 空手前进标定，覆盖 0.10–0.40 m/s 共七档。 |
| [omni_calibration.json](../realtime/omni_calibration.json) | 空手后退、横移、转向标定。 |
| [contract.json](../bundle/contract.json) | 31 轴关节顺序、Q0、Kp/Kd 和动作缩放。真机按 D 回零以该文件的 Q0 为目标。 |
| [provenance.json](provenance.json) | 策略和模型来源，以及随包标定的校验值。 |

空手平地仿真、ROS 遥控和真机空手接口读取同一组前进和全向标定。[空手平地验证](../verification/straight/RESULTS.md)

需在空手键盘仿真中使用旧版待命姿态时，启动命令可加 `--legacy-stand`。此选项仍使用 100K 策略、动作缩放和 PD。
