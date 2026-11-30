# `sentry_sensors` —— 双激光雷达驱动启动包

- **运行位置**：Nano-B (`192.168.10.2`)。
- **核心文件**：`launch/dual_lidar.launch.py`、`config/mid360s_config.json`、`config/dual_lidar.yaml`、`launch/sentry_odin1_lite.launch.py`。

## 代码要求与目的
一键拉起 **Livox Mid-360S (`192.168.10.50`)** 与 **Manifold Odin1 Lite (`192.168.10.60`)** 官方驱动，确保输出坐标系名严格对应 `sentry_description` 中的 `mid360s_link` 与 `odin1_lite_link`。

## 实车对接注意事项
1. `Point-LIO` 默认要求 `livox_ros_driver2` 输出 `CustomMsg` (`xfer_format=1`)，而通用点云融合需要 `PointCloud2` (`xfer_format=0`)——请导航组思考如何配置驱动双话题输出或轻量格式转换，避免重复拉起驱动。
2. 确认厂家提供的 Odin1 Lite 驱动包已安装 ARM64 (`aarch64` Ubuntu 22.04) 版本（放置说明见 `third_party/odin_sdk/README.md`）。
