# Dex 31 轴机器人模型

随包模型由 Dex-BlinkMimic 基于 `Tienkung_Dex_Model_All` 的 `451ff84b0e62ffce7d3156ef2eddfa1a2f7a8236` 适配。源 URDF 为 `Tienkung_Dex_Model_All/urdf/tiangong3.urdf`，SHA-256 为 `538ee30dab3c18fe575c1f97e943e02edf37205f9083fd070a6e49833eb0b6c6`。

仿真默认加载交付版 `model.mjb`。源 MJCF 区分显示网格和碰撞网格，包含 31 轴执行器、传感器和每脚七个碰撞胶囊。交付 MJB 按 100K 契约配置各轴被动粘性阻尼 **0.3005 N·m·s/rad**、干摩擦力矩 **0.3005 N·m**，以及脚底接触 `solref=[0.010, 1.0]`（秒、阻尼比）。伺服 Kd 见契约的 `kd` 字段。[源 MJCF](mjcf/dex_31.xml) · [100K 控制契约](../contract.json)

机器人模型和网格沿用开放原子开放硬件许可证第一版。[模型许可证](LICENSE)
