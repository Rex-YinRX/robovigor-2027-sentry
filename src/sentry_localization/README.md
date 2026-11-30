# `sentry_localization` —— 激光惯性里程计与开局重定位包

- **运行位置**：Nano-B (`192.168.10.2`)。
- **核心文件**：`config/point_lio_mid360.yaml`（Mid-360S 里程计配置）、`sentry_localization/relocalizer_node.py`（启动区重定位）、`odin_map_client.py`（迁移保留的 Odin 原生地图工具）。

## 代码要求与目的
仅使用拥有 360° 全景视野的 **Livox Mid-360S** 跑 `Point-LIO` 输出连续无跳变的 `odom -> base_footprint`，并由重定位节点在开局启动区对齐先验赛场地图输出稳定的 `map -> odom`。

## 现有问题与队员改进方向（请自行思考实现）
1. **对称场地开局错位**：2027 RMUL `12m × 8m` 场地呈中心对称，当前 `relocalizer_node.py` 仅使用 2D 边界点做点到点 ICP，若上场时车头摆放歪斜较大易收敛到错误局部解；实车扫出 `.pcd` 三维点云地图后，思考如何接入 3D GICP（见 `third_party.repos`）利用三维高地结构提高重定位鲁棒性。
2. **大 Yaw 旋转下的 Point-LIO 外参**：由于 Mid-360S 固连在大 Yaw 转台上，当大 Yaw 转动而底盘同时平移时，Point-LIO 输出的里程计位于雷达/IMU 系，思考如何与大 Yaw 编码器准确变换回底盘 `base_footprint` 系。
