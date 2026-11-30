# `data/` —— 运行时数据挂载目录（禁止入库）

本目录通过 `docker/docker-compose.yml` 直接映射到宿主机 NVMe SSD，所有内容均被 `.gitignore` 忽略：
- `data/videos/`：存放离线自瞄回放测试 `.mp4` / `.avi` 视频（由 `rv_camera/video_source.py` 读取）。
- `data/rosbags/`：存放雷达/导航调试 `rosbag2` 以及 `scripts/flight_recorder.sh` 赛中自动循环录制的申诉黑匣子数据包。
- `data/logs/`：存放节点性能诊断与异常日志。
