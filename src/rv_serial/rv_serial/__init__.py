# -*- coding: utf-8 -*-
"""
模块职责：rv_serial 包初始化导出入口
运行平台：Nano-A (自瞄板) / Nano-B (导航决策板) / PC 虚拟串口测试端
"""
from rv_serial.protocol import (
    PROTOCOL_SOF,
    CMD_ID_GIMBAL_STATE,
    CMD_ID_CHASSIS_ODOM,
    CMD_ID_REFEREE_STATE,
    CMD_ID_GIMBAL_CMD,
    CMD_ID_CHASSIS_CMD,
    GimbalStatePayload,
    ChassisOdomPayload,
    RefereeStatePayload,
    GimbalCmdPayload,
    ChassisCmdPayload,
    FrameUnpacker,
    get_crc8_checksum,
    get_crc16_checksum,
    pack_frame,
)

__all__ = [
    "PROTOCOL_SOF",
    "CMD_ID_GIMBAL_STATE",
    "CMD_ID_CHASSIS_ODOM",
    "CMD_ID_REFEREE_STATE",
    "CMD_ID_GIMBAL_CMD",
    "CMD_ID_CHASSIS_CMD",
    "GimbalStatePayload",
    "ChassisOdomPayload",
    "RefereeStatePayload",
    "GimbalCmdPayload",
    "ChassisCmdPayload",
    "FrameUnpacker",
    "get_crc8_checksum",
    "get_crc16_checksum",
    "pack_frame",
]
