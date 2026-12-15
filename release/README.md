# 100K 发布文件

| 文件 | 用途 |
| --- | --- |
| [calibration.json](calibration.json) | 空手前进标定，覆盖 0.10–0.40 m/s 共七档。 |
| [omni_calibration.json](../realtime/omni_calibration.json) | 空手后退、横移、转向标定。 |
| [contract.json](../bundle/contract.json) | 31 轴关节顺序、Q0、Kp/Kd 和动作缩放。 |
| [provenance.json](provenance.json) | 策略、模型来源和标定文件的校验值。 |
| [SHA256SUMS](../SHA256SUMS) | 当前 NewPD 发布快照的逐文件校验值。 |

空手平地仿真和 ROS 遥控读取同一组前进和全向标定。[空手平地验证](../verification/straight/RESULTS.md)
