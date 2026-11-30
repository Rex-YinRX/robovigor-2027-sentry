# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：RoboVigor 2027 上下位机统一 0xA5 协议编解码器、CRC8/CRC16 查表校验与流式状态机解包器
运行平台：Nano-A (自瞄云台桥) / Nano-B (底盘裁判桥) / PC 离线仿真与 CI 单元测试
依赖话题：纯字节流协议层，不强绑定 rclpy
核心坐标轴约定（上下位机唯一标准，严禁各自加负号！）：
  - 车体/云台/世界系：右手 FLU 坐标系（+X 前，+Y 左，+Z 上）
  - Yaw 角度/角速度：俯视逆时针（向左转）为正 (+rad, +rad/s)
  - Pitch 仰角/角速度：水平为 0，枪口抬头向上为正 (+rad, +rad/s)
  - 底盘速度 (vx, vy, wz)：vx 向前为正(m/s)，vy 向左横移为正(m/s)，wz 逆时针自转为正(rad/s)
重构与历史问题修复：
  1. 完整继承 mei_code/comm_node/pack.py 的 DJI 标准 CRC8 (init=0xFF) 与 CRC16 (init=0xFFFF) 查表；
  2. 彻底补齐旧代码缺失的 RX 流式接收解包状态机（抗粘包、抗半包截断、抗噪声错位 1 字节滑动重同步）；
  3. 移除旧代码在串口层暗自做二次负号取反和二次死区的隐蔽 Bug。
================================================================================
"""
from dataclasses import dataclass
import math
import struct
from typing import List, Tuple, Union

PROTOCOL_SOF = 0xA5
HEADER_LEN = 5          # SOF(1) + data_len(2) + seq(1) + crc8(1)
CMD_ID_LEN = 2          # uint16 LE
CRC16_LEN = 2           # uint16 LE
FRAME_OVERHEAD = HEADER_LEN + CMD_ID_LEN + CRC16_LEN  # 9 bytes
MAX_PAYLOAD_LEN = 256   # 防异常脏长度阻塞缓冲区的上限

# ------------------------------------------------------------------------------
# 上下行命令码定义 (Command IDs)
# ------------------------------------------------------------------------------
# 下位机 STM32 -> 上位机 Orin Nano
CMD_ID_GIMBAL_STATE = 0x0101    # STM32 -> Nano-A: 高频云台 IMU 四元数、编码器与实测弹速 (38B)
CMD_ID_CHASSIS_ODOM = 0x0102    # STM32 -> Nano-B: 底盘轮速里程计、大 Yaw 编码器、缓冲能量 (20B)
CMD_ID_REFEREE_STATE = 0x0103   # STM32 -> Nano-B: 2027 RMUL 3V3 裁判系统全字段状态 (28B)

# 上位机 Orin Nano -> 下位机 STM32
CMD_ID_GIMBAL_CMD = 0x0401      # Nano-A -> STM32: 云台绝对/相对目标角、角速度前馈与开火指令 (19B)
CMD_ID_CHASSIS_CMD = 0x0402     # Nano-B -> STM32: 全向底盘 vx/vy/wz 与小陀螺档位指令 (14B)

# ------------------------------------------------------------------------------
# DJI / RoboMaster 标准 CRC8 与 CRC16 查表（直接继承自旧仓 pack.py）
# ------------------------------------------------------------------------------
CRC8_TABLE = (
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83, 0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E, 0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0, 0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D, 0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5, 0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58, 0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6, 0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B, 0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F, 0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92, 0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C, 0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1, 0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49, 0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4, 0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A, 0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7, 0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35,
)

CRC16_TABLE = (
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF,
    0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E,
    0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
    0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD,
    0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C,
    0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
    0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB,
    0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
    0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A,
    0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9,
    0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
    0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738,
    0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
    0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7,
    0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036,
    0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
    0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5,
    0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
    0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134,
    0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3,
    0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
    0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232,
    0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
    0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1,
    0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330,
    0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1EF1, 0x0F78,
)


def get_crc8_checksum(data: Union[bytes, bytearray, memoryview]) -> int:
    """计算 DJI 标准 CRC8 校验码 (初值 0xFF)。"""
    crc = 0xFF
    for byte in data:
        crc = CRC8_TABLE[crc ^ byte]
    return crc


def get_crc16_checksum(data: Union[bytes, bytearray, memoryview]) -> int:
    """计算 DJI 标准 CRC16 校验码 (初值 0xFFFF)。"""
    crc = 0xFFFF
    for byte in data:
        crc = (crc >> 8) ^ CRC16_TABLE[(crc ^ byte) & 0x00FF]
    return crc


def pack_frame(cmd_id: int, payload: bytes, seq: int) -> bytes:
    """
    将任意 payload 封装为标准 0xA5 协议帧：
    [SOF:1B=0xA5][data_len:2B][seq:1B][crc8:1B][cmd_id:2B][payload:NB][crc16:2B]
    """
    data_len = len(payload)
    if data_len > MAX_PAYLOAD_LEN:
        raise ValueError(f"Payload too large: {data_len} > {MAX_PAYLOAD_LEN}")
    header_no_crc = struct.pack("<BHB", PROTOCOL_SOF, data_len, seq & 0xFF)
    crc8 = get_crc8_checksum(header_no_crc)
    body_no_crc16 = header_no_crc + struct.pack("<BH", crc8, cmd_id & 0xFFFF) + payload
    crc16 = get_crc16_checksum(body_no_crc16)
    return body_no_crc16 + struct.pack("<H", crc16)


def quat_to_euler_flu(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """
    将 FLU 右手系单位四元数 (x, y, z, w) 转换为：
      - roll_rad  : 绕 +X 轴横滚角
      - pitch_rad : 枪管相对水平面仰角（注意：抬头向上为正 +rad，与协议唯一标准一致！）
      - yaw_rad   : 绕 +Z 轴航向角（俯视逆时针向左为正 +rad）
    """
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        return 0.0, 0.0, 0.0
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # 标准 ZYX RPY 中绕 +Y 旋转正角会使 +X 向下 (z = -sin(p_std))，因此仰角 elevation = -p_std
    sinp_std = 2.0 * (qw * qy - qz * qx)
    sinp_std = max(-1.0, min(1.0, sinp_std))
    pitch_elevation = -math.asin(sinp_std)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch_elevation, yaw


def euler_flu_to_quat(roll: float, pitch_elevation: float, yaw: float) -> Tuple[float, float, float, float]:
    """将 (roll, pitch_elevation[抬头+], yaw[左转+]) 转为 FLU 四元数 (qx, qy, qz, qw)。"""
    p_std = -pitch_elevation
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(p_std * 0.5)
    sp = math.sin(p_std * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


# ==============================================================================
# 五类核心业务报文结构体与编解码函数（全部小端序 Little-Endian `<`）
# ==============================================================================

@dataclass
class GimbalStatePayload:
    """0x0101: 下位机 -> Nano-A (38 bytes = <BBfffffffff)"""
    FMT = "<BBfffffffff"
    SIZE = struct.calcsize(FMT)  # 38 bytes

    control_mode: int = 1
    robot_color: int = 1           # 1=RED, 2=BLUE
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0
    yaw_vel_rad_s: float = 0.0
    pitch_vel_rad_s: float = 0.0
    big_yaw_encoder_rad: float = 0.0
    small_yaw_encoder_rad: float = 0.0
    bullet_speed_mps: float = 23.5

    def to_bytes(self) -> bytes:
        return struct.pack(
            self.FMT,
            self.control_mode & 0xFF,
            self.robot_color & 0xFF,
            float(self.qx),
            float(self.qy),
            float(self.qz),
            float(self.qw),
            float(self.yaw_vel_rad_s),
            float(self.pitch_vel_rad_s),
            float(self.big_yaw_encoder_rad),
            float(self.small_yaw_encoder_rad),
            float(self.bullet_speed_mps),
        )

    @classmethod
    def from_bytes(cls, buf: bytes) -> "GimbalStatePayload":
        if len(buf) != cls.SIZE:
            raise ValueError(f"GimbalStatePayload size mismatch: {len(buf)} != {cls.SIZE}")
        return cls(*struct.unpack(cls.FMT, buf))


@dataclass
class ChassisOdomPayload:
    """0x0102: 下位机 -> Nano-B (20 bytes = <fffff)"""
    FMT = "<fffff"
    SIZE = struct.calcsize(FMT)  # 20 bytes

    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    wz_rad_s: float = 0.0
    big_yaw_encoder_rad: float = 0.0
    buffer_energy_j: float = 60.0

    def to_bytes(self) -> bytes:
        return struct.pack(
            self.FMT,
            float(self.vx_m_s),
            float(self.vy_m_s),
            float(self.wz_rad_s),
            float(self.big_yaw_encoder_rad),
            float(self.buffer_energy_j),
        )

    @classmethod
    def from_bytes(cls, buf: bytes) -> "ChassisOdomPayload":
        if len(buf) != cls.SIZE:
            raise ValueError(f"ChassisOdomPayload size mismatch: {len(buf)} != {cls.SIZE}")
        return cls(*struct.unpack(cls.FMT, buf))


@dataclass
class RefereeStatePayload:
    """0x0103: 下位机 -> Nano-B (28 bytes = <BBHHHHHHfBBBBHHBB)"""
    FMT = "<BBHHHHHHfBBBBHHBB"
    SIZE = struct.calcsize(FMT)  # 28 bytes

    robot_color: int = 1                 # 1=RED, 2=BLUE
    game_progress: int = 0               # 0..5 (4=IN_MATCH)
    stage_remain_time_s: int = 300
    current_hp: int = 400
    max_hp: int = 400
    shooter_heat: int = 0
    shooter_heat_limit: int = 260
    projectile_allowance_17mm: int = 750
    chassis_buffer_energy_j: float = 60.0

    # status_bits: bit0=is_weakened, bit1=is_invincible, bit2=shooter_power_on, bit3=chassis_power_on
    is_weakened: bool = False
    is_invincible: bool = False
    shooter_power_on: bool = True
    chassis_power_on: bool = True

    # rfid_bits: bit0=own_supply_zone, bit1=central_zone, bit2=own_highland_zone
    rfid_own_supply_zone: bool = False
    rfid_central_zone: bool = False
    rfid_own_highland_zone: bool = False

    central_zone_status: int = 0
    shooter_cooling_rate: int = 30
    own_control_score: int = 600
    enemy_control_score: int = 600
    hurt_armor_id: int = 255             # 0..3, 255=无受击
    hurt_type: int = 0                   # 0=无, 1=17mm(20HP), 2=42mm(200HP)

    def to_bytes(self) -> bytes:
        status_bits = (
            (1 if self.is_weakened else 0)
            | ((1 if self.is_invincible else 0) << 1)
            | ((1 if self.shooter_power_on else 0) << 2)
            | ((1 if self.chassis_power_on else 0) << 3)
        )
        rfid_bits = (
            (1 if self.rfid_own_supply_zone else 0)
            | ((1 if self.rfid_central_zone else 0) << 1)
            | ((1 if self.rfid_own_highland_zone else 0) << 2)
        )
        return struct.pack(
            self.FMT,
            self.robot_color & 0xFF,
            self.game_progress & 0xFF,
            self.stage_remain_time_s & 0xFFFF,
            self.current_hp & 0xFFFF,
            self.max_hp & 0xFFFF,
            self.shooter_heat & 0xFFFF,
            self.shooter_heat_limit & 0xFFFF,
            self.projectile_allowance_17mm & 0xFFFF,
            float(self.chassis_buffer_energy_j),
            status_bits & 0xFF,
            rfid_bits & 0xFF,
            self.central_zone_status & 0xFF,
            self.shooter_cooling_rate & 0xFF,
            self.own_control_score & 0xFFFF,
            self.enemy_control_score & 0xFFFF,
            self.hurt_armor_id & 0xFF,
            self.hurt_type & 0xFF,
        )

    @classmethod
    def from_bytes(cls, buf: bytes) -> "RefereeStatePayload":
        if len(buf) != cls.SIZE:
            raise ValueError(f"RefereeStatePayload size mismatch: {len(buf)} != {cls.SIZE}")
        unpacked = struct.unpack(cls.FMT, buf)
        status_bits = unpacked[9]
        rfid_bits = unpacked[10]
        return cls(
            robot_color=unpacked[0],
            game_progress=unpacked[1],
            stage_remain_time_s=unpacked[2],
            current_hp=unpacked[3],
            max_hp=unpacked[4],
            shooter_heat=unpacked[5],
            shooter_heat_limit=unpacked[6],
            projectile_allowance_17mm=unpacked[7],
            chassis_buffer_energy_j=unpacked[8],
            is_weakened=bool(status_bits & 0x01),
            is_invincible=bool(status_bits & 0x02),
            shooter_power_on=bool(status_bits & 0x04),
            chassis_power_on=bool(status_bits & 0x08),
            rfid_own_supply_zone=bool(rfid_bits & 0x01),
            rfid_central_zone=bool(rfid_bits & 0x02),
            rfid_own_highland_zone=bool(rfid_bits & 0x04),
            central_zone_status=unpacked[11],
            shooter_cooling_rate=unpacked[12],
            own_control_score=unpacked[13],
            enemy_control_score=unpacked[14],
            hurt_armor_id=unpacked[15],
            hurt_type=unpacked[16],
        )


@dataclass
class GimbalCmdPayload:
    """0x0401: Nano-A -> 下位机 (19 bytes = <BffffBB)"""
    FMT = "<BffffBB"
    SIZE = struct.calcsize(FMT)  # 19 bytes

    mode: int = 1
    yaw_target_rad: float = 0.0
    pitch_target_rad: float = 0.0
    yaw_vel_ff_rad_s: float = 0.0
    pitch_vel_ff_rad_s: float = 0.0
    fire: int = 0
    target_id: int = 0

    def to_bytes(self) -> bytes:
        return struct.pack(
            self.FMT,
            self.mode & 0xFF,
            float(self.yaw_target_rad),
            float(self.pitch_target_rad),
            float(self.yaw_vel_ff_rad_s),
            float(self.pitch_vel_ff_rad_s),
            self.fire & 0xFF,
            self.target_id & 0xFF,
        )

    @classmethod
    def from_bytes(cls, buf: bytes) -> "GimbalCmdPayload":
        if len(buf) != cls.SIZE:
            raise ValueError(f"GimbalCmdPayload size mismatch: {len(buf)} != {cls.SIZE}")
        return cls(*struct.unpack(cls.FMT, buf))


def pack_legacy_autoaim_0401(yaw_deg: float, pitch_deg: float, fire: int, seq: int) -> bytes:
    """兼容 2026 旧版 9 字节 (<ffB, 角度制) 云台电控固件打包辅助函数。"""
    payload = struct.pack("<ffB", float(yaw_deg), float(pitch_deg), int(fire) & 0xFF)
    return pack_frame(CMD_ID_GIMBAL_CMD, payload, seq)


@dataclass
class ChassisCmdPayload:
    """0x0402: Nano-B -> 下位机 (14 bytes = <fffBB)"""
    FMT = "<fffBB"
    SIZE = struct.calcsize(FMT)  # 14 bytes

    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    wz_rad_s: float = 0.0
    spin_gear: int = 0          # 0=关闭小陀螺, 1=低速移动陀螺, 2=驻守高速变速陀螺
    follow_gimbal: int = 1      # 1=线速度定义在大 Yaw 朝向系，由下位机按编码器分解四轮

    def to_bytes(self) -> bytes:
        return struct.pack(
            self.FMT,
            float(self.vx_m_s),
            float(self.vy_m_s),
            float(self.wz_rad_s),
            self.spin_gear & 0xFF,
            self.follow_gimbal & 0xFF,
        )

    @classmethod
    def from_bytes(cls, buf: bytes) -> "ChassisCmdPayload":
        if len(buf) != cls.SIZE:
            raise ValueError(f"ChassisCmdPayload size mismatch: {len(buf)} != {cls.SIZE}")
        return cls(*struct.unpack(cls.FMT, buf))


# ==============================================================================
# RX 流式状态机解包器（支持任意切块喂入、粘包连解与 1 字节滑动错位重同步）
# ==============================================================================
@dataclass
class DecodedFrame:
    cmd_id: int
    seq: int
    payload: bytes


class FrameUnpacker:
    """
    0xA5 字节流状态机解包器：
    当发生串口乱码或数据段恰好包含伪造的 0xA5 字节时，若 CRC8 或 CRC16 校验失败，
    仅向前滑动丢弃 1 个字节（绝不盲目丢弃整帧长度！），确保紧跟其后的真实 0xA5 帧 100% 不漏解。
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.frames_ok = 0
        self.crc8_errors = 0
        self.crc16_errors = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: Union[bytes, bytearray]) -> List[DecodedFrame]:
        if chunk:
            self._buf.extend(chunk)

        results: List[DecodedFrame] = []

        while True:
            # Step 1: 寻找帧头 SOF (0xA5)
            sof_idx = self._buf.find(PROTOCOL_SOF)
            if sof_idx == -1:
                self._buf.clear()
                break
            if sof_idx > 0:
                del self._buf[:sof_idx]

            # Step 2: 等待凑齐 5 字节帧头
            if len(self._buf) < HEADER_LEN:
                break

            _, data_len, seq, header_crc8 = struct.unpack_from("<BHBB", self._buf, 0)

            # Step 3: 校验长度合法性与帧头 CRC8
            if data_len > MAX_PAYLOAD_LEN or get_crc8_checksum(self._buf[:4]) != header_crc8:
                self.crc8_errors += 1
                del self._buf[:1]  # 滑动 1 字节重寻真 0xA5
                continue

            total_len = FRAME_OVERHEAD + data_len
            # Step 4: 等待凑齐整帧字节（半包等待下次 feed）
            if len(self._buf) < total_len:
                break

            # Step 5: 校验整包 CRC16
            expected_crc16 = struct.unpack_from("<H", self._buf, total_len - CRC16_LEN)[0]
            calc_crc16 = get_crc16_checksum(memoryview(self._buf)[: total_len - CRC16_LEN])
            if calc_crc16 != expected_crc16:
                self.crc16_errors += 1
                del self._buf[:1]  # 滑动 1 字节重同步
                continue

            # Step 6: 提取合法帧并继续循环（处理粘包连发）
            cmd_id = struct.unpack_from("<H", self._buf, HEADER_LEN)[0]
            payload = bytes(self._buf[HEADER_LEN + CMD_ID_LEN : total_len - CRC16_LEN])
            del self._buf[:total_len]

            self.frames_ok += 1
            results.append(DecodedFrame(cmd_id=cmd_id, seq=seq, payload=payload))

        return results
