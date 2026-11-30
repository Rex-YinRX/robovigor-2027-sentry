#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
模块职责：配合 socat 虚拟串口对模拟 STM32 下位机收发 0xA5 报文（无电控板时联调 rv_serial 用）
用法：
  1. 终端 1：bash tools/virtual_serial/run_socat_pair.sh
  2. 终端 2：python3 tools/virtual_serial/virtual_mcu_emulator.py --port /tmp/rv_vtty_mcu --role gimbal
  3. 终端 3：ros2 launch rv_serial gimbal_bridge.launch.py serial_port:=/tmp/rv_vtty_ros
"""
import argparse
import math
from pathlib import Path
import sys
import time

import serial

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "rv_serial"))

from rv_serial.protocol import (  # noqa: E402
    CMD_ID_CHASSIS_CMD,
    CMD_ID_CHASSIS_ODOM,
    CMD_ID_GIMBAL_CMD,
    CMD_ID_GIMBAL_STATE,
    CMD_ID_REFEREE_STATE,
    ChassisCmdPayload,
    ChassisOdomPayload,
    FrameUnpacker,
    GimbalCmdPayload,
    GimbalStatePayload,
    RefereeStatePayload,
    euler_flu_to_quat,
    pack_frame,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="Virtual STM32 0xA5 serial responder")
    parser.add_argument("--port", type=str, default="/tmp/rv_vtty_mcu")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--role", choices=["gimbal", "chassis"], default="gimbal")
    args = parser.parse_args()

    ser = serial.Serial(port=args.port, baudrate=args.baud, timeout=0.005)
    unpacker = FrameUnpacker()
    seq = 0
    t0 = time.monotonic()
    print(f"[VirtualMCU] Emulating '{args.role}' on {args.port} @ {args.baud} ... Ctrl+C to stop.")

    try:
        while True:
            t = time.monotonic() - t0
            if args.role == "gimbal":
                qx, qy, qz, qw = euler_flu_to_quat(0.0, 0.0, 0.4 * math.sin(t))
                pkt = pack_frame(
                    CMD_ID_GIMBAL_STATE,
                    GimbalStatePayload(robot_color=1, qx=qx, qy=qy, qz=qz, qw=qw, bullet_speed_mps=23.5).to_bytes(),
                    seq=seq,
                )
                ser.write(pkt)
            else:
                ser.write(
                    pack_frame(CMD_ID_CHASSIS_ODOM, ChassisOdomPayload().to_bytes(), seq=seq)
                    + pack_frame(CMD_ID_REFEREE_STATE, RefereeStatePayload(game_progress=4).to_bytes(), seq=seq)
                )

            seq = (seq + 1) & 0xFF
            if ser.in_waiting > 0:
                for f in unpacker.feed(ser.read(ser.in_waiting)):
                    if f.cmd_id == CMD_ID_GIMBAL_CMD:
                        c = GimbalCmdPayload.from_bytes(f.payload)
                        print(f"\r[RX 0x0401] yaw={c.yaw_target_rad:+.3f} pitch={c.pitch_target_rad:+.3f} fire={c.fire}", end="")
                    elif f.cmd_id == CMD_ID_CHASSIS_CMD:
                        c = ChassisCmdPayload.from_bytes(f.payload)
                        print(f"\r[RX 0x0402] vx={c.vx_m_s:+.2f} vy={c.vy_m_s:+.2f} gear={c.spin_gear}", end="")
            time.sleep(0.005 if args.role == "gimbal" else 0.02)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
