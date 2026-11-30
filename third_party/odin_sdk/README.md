# `third_party/odin_sdk/` —— Manifold Odin1 Lite 驱动适配说明（ARM64 / JetPack 6.2.1）

哨兵双雷达方案中，**Manifold Odin1 Lite** 负责前向 `120° × 90°` 高密度近距离低矮障碍补盲（与 `Livox Mid-360S` 的 `360°` 全局点云在 `sentry_perception` 中实时融合）。

## 1. 驱动包放置约定

由于厂家 SDK 安装包不在公开 GitHub 分发，请队长从战队网盘下载适配 **Ubuntu 22.04 (`aarch64` ARM64 / `x86_64`)** 的官方驱动压缩包放置于本目录（二进制 deb/tar 已忽略）：
- `manifold-lc-sdk_<version>_arm64.deb`
- `odin_ros_driver_rev1`（ROS 2 Humble 源码/安装包）

## 2. 容器内检测与降级保护机制

- `docker/Dockerfile.jetson.nav` 会自动检测本目录下是否存在官方 SDK 安装包并完成安装；
- 若尚未放入 Odin1 Lite SDK，`sentry_sensors/launch/dual_lidar.launch.py` 支持通过 `enable_odin:=false` 仅运行 `Mid-360S` 单雷达，确保不阻塞前期建图与导航联调。
