#!/usr/bin/env bash
# ==============================================================================
# run_socat_pair.sh —— 在无 STM32 硬件时创建一对本地虚拟串口供 rv_serial 与模拟器对发
# 用法：
#   终端 1：bash tools/virtual_serial/run_socat_pair.sh
#   终端 2：python3 tools/virtual_serial/virtual_mcu_emulator.py --port /tmp/rv_vtty_mcu --mode gimbal
#   终端 3：ros2 launch rv_serial gimbal_bridge.launch.py serial_port:=/tmp/rv_vtty_ros
# ==============================================================================
set -euo pipefail

UPPER_PORT="${1:-/tmp/rv_vtty_ros}"
MCU_PORT="${2:-/tmp/rv_vtty_mcu}"

echo "[VirtualSerial] Creating linked virtual PTY pair:"
echo "  ROS Node Side : ${UPPER_PORT}"
echo "  STM32 MCU Side: ${MCU_PORT}"
echo "Press Ctrl+C to terminate."

exec socat -d -d "pty,raw,echo=0,link=${UPPER_PORT}" "pty,raw,echo=0,link=${MCU_PORT}"
