# `sentry_perception` —— 双雷达点云投影、车身自滤除与融合包

- **运行位置**：Nano-B (`192.168.10.2`)。
- **核心文件**：`sentry_perception/cloud_fusion_node.py`、`config/perception_filter.yaml`、`config/sentry_pointcloud_to_scan.yaml`（已将旧版 `±60°` 视野限制修正为 `360°`）。

## 代码要求与目的
Mid-360S 和 Odin1 Lite 都装在大 Yaw 转台上。本包必须实时利用下位机上传的大 Yaw 编码器 TF，把两路点云统一变换到水平底盘系 `base_footprint`，剔除本车 `0.30m` 内的遮挡点，截取平地障碍物输出 `/perception/obstacle_cloud` 与 `/scan` 给 Nav2。

## 现有问题与队员改进方向（请自行思考实现）
1. **大 Yaw 旋转点云拖影**：当前 TF 查询使用的是最新时刻变换，当大 Yaw 快速摆头时，若雷达帧时间戳与电机编码器时间戳未严格插值对齐，看到的墙壁会跟着晃动。
2. **制动俯仰导致的地面误检**：全向轮高速急停时车体会轻微前倾，单纯靠固定高度 `z > 0.08m` 切片可能把前方地面误判为障碍物导致急刹；思考如何结合 IMU 水平姿态或简单地面法向滤波解决。
3. **算力优化**：实车两颗雷达全开时 Python 点云遍历开销较大，评估是否需要改写为 C++ PCL 组件节点。
