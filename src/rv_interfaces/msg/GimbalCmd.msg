# ==============================================================================
# GimbalCmd.msg —— Nano-A (rv_autoaim) -> 云台下位机 (rv_serial/gimbal_bridge)
# 对应串口上行报文：CMD_ID_GIMBAL_CMD (0x0401)，推荐频率 120Hz ~ 250Hz
# 历史 Bug 根除规范：
#   严禁在自瞄端和串口端重复取负号或重复施加死区！
#   本消息所有角度均严格遵循右手系唯一标准：Yaw 向左逆时针为正(+rad)，Pitch 抬头为正(+rad)。
# ==============================================================================

uint8 MODE_HOLD_OR_SCAN = 0
uint8 MODE_TRACK_ABSOLUTE = 1
uint8 MODE_TRACK_RELATIVE = 2

uint8 FIRE_OFF = 0
uint8 FIRE_PERMIT = 1

std_msgs/Header header

uint8 mode                    # 0=扫描/保持, 1=世界系绝对角跟踪(推荐), 2=相对角度误差过渡模式
float32 yaw_target_rad        # 目标绝对航向角(MODE=1) 或 相对角度差(MODE=2)，单位 rad (左正右负)
float32 pitch_target_rad      # 目标绝对仰角(MODE=1) 或 相对仰角差(MODE=2)，单位 rad (上正下负)
float32 yaw_vel_ff_rad_s      # Yaw 角速度前馈量 (rad/s)
float32 pitch_vel_ff_rad_s    # Pitch 角速度前馈量 (rad/s)

uint8 fire                    # 开火指令：0=停火，1=允许击发（下位机仍需做热量 <240 底层硬保护！）
uint8 target_id               # 当前锁定目标编号 (1=重装, 3=步兵, 7=哨兵, 0=无目标)
float32 target_distance_m     # 当前锁定目标三维距离 (m)
float64 source_timestamp      # 相机采图单调时钟时间戳 (sec)，用于统计端到端流水线延迟
