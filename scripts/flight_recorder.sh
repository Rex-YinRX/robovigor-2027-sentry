#!/usr/bin/env bash
# ==============================================================================
# flight_recorder.sh —— 赛中黑匣子自动分段循环录包与磁盘水位自动清理脚本
# 运行平台：Nano-B (flight-recorder 容器)
# 规则背景：《RMUL 2027 比赛规则》第 8.1 节规定申诉须在赛后 5 分钟内提交客观证据。
# 设计要点：
#   1. 仅录制轻量高价值战术与裁判话题（不录原始双雷达高带宽点云，避免撑爆 NVMe）；
#   2. 每 60 秒自动切片分段 (--max-bag-duration 60)；
#   3. 后台每 15 秒巡检磁盘占用率，超过 80% 自动按时间从最旧包起滚动清理，绝不爆盘！
# ==============================================================================
set -euo pipefail

BAG_ROOT="${BAG_ROOT:-/ws/data/rosbags}"
MAX_DISK_USAGE_PCT="${MAX_DISK_USAGE_PCT:-80}"

mkdir -p "${BAG_ROOT}"

# 加载 ROS 2 与自定义消息环境
if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [[ -f /ws/install/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /ws/install/setup.bash
fi

cleanup_old_bags() {
  while true; do
    usage=$(df -P "${BAG_ROOT}" | awk 'NR==2 {gsub("%","",$5); print $5}')
    if [[ "${usage}" -ge "${MAX_DISK_USAGE_PCT}" ]]; then
      oldest=$(find "${BAG_ROOT}" -mindepth 1 -maxdepth 1 -type d -name "match_*" | sort | head -n 1 || true)
      if [[ -n "${oldest}" ]]; then
        echo "[FlightRecorder] Disk usage ${usage}% >= ${MAX_DISK_USAGE_PCT}%, pruning oldest bag: ${oldest}"
        rm -rf "${oldest}"
      else
        break
      fi
    else
      break
    fi
  done
}

# 启动后台磁盘水位守护协程
(
  while true; do
    cleanup_old_bags
    sleep 15
  done
) &
WATCHDOG_PID=$!
trap 'kill ${WATCHDOG_PID} 2>/dev/null || true' EXIT

SESSION_TAG="match_$(date +%Y%m%d_%H%M%S)"
OUTPUT_DIR="${BAG_ROOT}/${SESSION_TAG}"

echo "[FlightRecorder] Starting circular black-box recording -> ${OUTPUT_DIR}"

exec ros2 bag record \
  --output "${OUTPUT_DIR}" \
  --max-bag-duration 60 \
  /referee/state \
  /autoaim/target \
  /autoaim/gimbal_cmd \
  /decision/vision_ctrl \
  /chassis/odom \
  /chassis/spin_gear \
  /cmd_vel \
  /odom \
  /tf \
  /tf_static
