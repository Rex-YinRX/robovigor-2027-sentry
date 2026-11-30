# 上下位机 `0xA5` 双向串口通信协议手册 (`docs/serial_protocol.md`)

> **上下位机唯一契约**：本协议由 `src/rv_serial/rv_serial/protocol.py` 实现，覆盖 Nano-A ↔ 云台 STM32（`/dev/rv_gimbal`）与 Nano-B ↔ 底盘 STM32（`/dev/rv_chassis`）全部双向报文。
> - **波特率**：`921600 bps`，8N1，无流控，小端字节序（Little-Endian, `<`）。
> - **唯一右手坐标系标准（严禁在自瞄或串口任一端私自加负号！）**：
>   - **FLU 右手系**：`+X` 向前，`+Y` 向左，`+Z` 向上；
>   - **Yaw**：俯视逆时针（向左转）为正 (`+rad`)；
>   - **Pitch**：水平面为 `0`，枪口抬头向上为正 (`+rad`)，低头向下为负 (`-rad`)；
>   - **底盘速度**：`vx > 0` 向前，`vy > 0` 向左横移，`wz > 0` 逆时针自转。

---

## 一、`0xA5` 通用帧结构与状态机解包流程

所有上下行报文统一封装为以下帧格式（总字节数 = `9 + data_length`）：

| 字段 | 字节偏移 | 长度 | 类型 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `SOF` | `0` | `1 B` | `uint8_t` | 固定帧头 `0xA5` |
| `data_length` | `1..2` | `2 B` | `uint16_t` | 仅指 `payload` 数据段长度（不含帧头、`cmd_id` 和校验） |
| `seq` | `3` | `1 B` | `uint8_t` | 递增包序号 `0..255`，用于丢包统计 |
| `crc8` | `4` | `1 B` | `uint8_t` | 对字节 `[0..3]` 计算 DJI 标准 CRC8（初值 `0xFF`） |
| `cmd_id` | `5..6` | `2 B` | `uint16_t` | 命令码（区分 5 类业务报文） |
| `payload` | `7 .. 6+N` | `N B` | `struct` | 小端紧凑打包结构体 (`__attribute__((packed))`) |
| `crc16` | `7+N .. 8+N` | `2 B` | `uint16_t` | 对字节 `[0 .. 6+N]` 整帧计算 DJI 标准 CRC16（初值 `0xFFFF`） |

```mermaid
stateDiagram-v2
    [*] --> WAIT_SOF
    WAIT_SOF --> READ_HEADER: "发现 0xA5"
    READ_HEADER --> VERIFY_CRC8: "缓冲 >= 5 字节"
    VERIFY_CRC8 --> WAIT_SOF: "CRC8 错或 len>256 (滑动丢弃 1 字节重同步)"
    VERIFY_CRC8 --> READ_BODY: "CRC8 校验通过"
    READ_BODY --> VERIFY_CRC16: "缓冲 >= 9 + data_length"
    VERIFY_CRC16 --> WAIT_SOF: "CRC16 错误 (滑动丢弃 1 字节防漏真 0xA5)"
    VERIFY_CRC16 --> DISPATCH_FRAME: "CRC16 校验通过"
    DISPATCH_FRAME --> WAIT_SOF: "弹出完整帧并继续解析粘包"
```

---

## 二、全部 5 类业务报文 C 结构体与字节偏移表

### 1. `0x0101` 云台 IMU 与实测弹速（STM32 → Nano-A，200~500 Hz，Payload = `38 B`）
```c
typedef struct __attribute__((packed)) {
    uint8_t control_mode;          // offset 0:  0=IDLE, 1=AUTOAIM, 2=PATROL_SCAN
    uint8_t robot_color;           // offset 1:  1=RED, 2=BLUE
    float   qx, qy, qz, qw;        // offset 2..17:  云台 IMU 世界系 FLU 单位四元数
    float   yaw_vel_rad_s;         // offset 18..21: Yaw 角速度 (rad/s)
    float   pitch_vel_rad_s;       // offset 22..25: Pitch 仰角速度 (rad/s)
    float   big_yaw_encoder_rad;   // offset 26..29: 大 Yaw 编码器角 (rad)
    float   small_yaw_encoder_rad; // offset 30..33: 小 Yaw 相对大 Yaw 编码器角 (rad)
    float   bullet_speed_mps;      // offset 34..37: 实测 17mm 弹速 (m/s，默认 23.5)
} rv_gimbal_state_t;               // sizeof = 38 bytes (<BBfffffffff)
```

### 2. `0x0102` 底盘轮速里程计与大 Yaw 编码器（STM32 → Nano-B，100 Hz，Payload = `20 B`）
```c
typedef struct __attribute__((packed)) {
    float vx_m_s;                  // offset 0..3:   底盘前进线速度 (m/s)
    float vy_m_s;                  // offset 4..7:   底盘左移线速度 (m/s)
    float wz_rad_s;                // offset 8..11:  底盘逆时针自转角速度 (rad/s)
    float big_yaw_encoder_rad;     // offset 12..15: 大 Yaw 相对底盘转角 (双雷达 TF 命脉!)
    float buffer_energy_j;         // offset 16..19: 当前缓冲能量 (0~60.0 J)
} rv_chassis_odom_t;               // sizeof = 20 bytes (<fffff)
```

### 3. `0x0103` 2027 RMUL 3V3 裁判系统全字段（STM32 → Nano-B，10~20 Hz，Payload = `28 B`）
```c
typedef struct __attribute__((packed)) {
    uint8_t  robot_color;               // offset 0:  1=RED, 2=BLUE
    uint8_t  game_progress;             // offset 1:  0=未开始..4=比赛中(300s), 5=结算
    uint16_t stage_remain_time_s;       // offset 2..3
    uint16_t current_hp;                // offset 4..5:  0..400
    uint16_t max_hp;                    // offset 6..7:  400
    uint16_t shooter_heat;              // offset 8..9:  0..260+
    uint16_t shooter_heat_limit;        // offset 10..11: 260
    uint16_t projectile_allowance_17mm; // offset 12..13: 0..750 (局内不可买弹)
    float    chassis_buffer_energy_j;   // offset 14..17: 0..60.0 J
    uint8_t  status_bits;               // offset 18: bit0=is_weakened, bit1=is_invincible, bit2=shooter_pwr, bit3=chassis_pwr
    uint8_t  rfid_bits;                 // offset 19: bit0=own_supply, bit1=central_zone, bit2=own_highland
    uint8_t  central_zone_status;       // offset 20: 0=中立, 1=己方, 2=敌方, 3=争夺
    uint8_t  shooter_cooling_rate;      // offset 21: 30/s
    uint16_t own_control_score;         // offset 22..23: 600 -> 0
    uint16_t enemy_control_score;       // offset 24..25: 600 -> 0
    uint8_t  hurt_armor_id;             // offset 26: 0=前, 1=左, 2=后, 3=右, 255=无
    uint8_t  hurt_type;                 // offset 27: 0=无, 1=17mm(20HP), 2=42mm(200HP)
} rv_referee_state_t;                   // sizeof = 28 bytes (<BBHHHHHHfBBBBHHBB)
```

### 4. `0x0401` 自瞄云台控制与开火指令（Nano-A → STM32，120~250 Hz，Payload = `19 B`）
```c
typedef struct __attribute__((packed)) {
    uint8_t mode;                  // offset 0:  0=保持/扫描, 1=绝对角跟踪(推荐), 2=相对角过渡
    float   yaw_target_rad;        // offset 1..4:   目标 Yaw (rad, 左正右负)
    float   pitch_target_rad;      // offset 5..8:   目标 Pitch (rad, 抬头正低头负)
    float   yaw_vel_ff_rad_s;      // offset 9..12:  Yaw 角速度前馈 (rad/s)
    float   pitch_vel_ff_rad_s;    // offset 13..16: Pitch 角速度前馈 (rad/s)
    uint8_t fire;                  // offset 17: 0=停火, 1=开火许可 (下位机须保底热量<240)
    uint8_t target_id;             // offset 18: 1=重装, 3=步兵, 7=哨兵, 0=无目标
} rv_gimbal_cmd_t;                 // sizeof = 19 bytes (<BffffBB)
```

### 5. `0x0402` 全向底盘速度与小陀螺控制（Nano-B → STM32，50~100 Hz，Payload = `14 B`）
```c
typedef struct __attribute__((packed)) {
    float   vx_m_s;                // offset 0..3:  前向线速度 (m/s)
    float   vy_m_s;                // offset 4..7:  左向横移线速度 (m/s)
    float   wz_rad_s;              // offset 8..11: 自转角速度 (rad/s)
    uint8_t spin_gear;             // offset 12: 0=关闭, 1=低速移动陀螺, 2=高速变速防反瞄陀螺
    uint8_t follow_gimbal;         // offset 13: 1=vx/vy定义在大Yaw朝向系，由下位机按编码器解算四轮
} rv_chassis_cmd_t;                // sizeof = 14 bytes (<fffBB)
```
