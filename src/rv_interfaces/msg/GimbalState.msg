# ==============================================================================
# GimbalState.msg —— 云台下位机 (STM32) -> Nano-A (rv_serial/gimbal_bridge)
# 对应串口下行报文：CMD_ID_GIMBAL_STATE (0x0101)，推荐频率 200Hz ~ 500Hz
# 唯一右手坐标系标准：
#   - 惯性世界系 (world, FLU)：+X 水平朝前，+Y 水平朝左，+Z 竖直向上
#   - Yaw 正方向：俯视逆时针（向左转）为正 (+rad)，范围 [-pi, +pi]
#   - Pitch 仰角正方向：水平为 0，枪口向上抬为正 (+rad)，向下低头为负 (-rad)
# ==============================================================================

uint8 MODE_IDLE = 0
uint8 MODE_AUTOAIM = 1
uint8 MODE_PATROL_SCAN = 2

uint8 COLOR_UNKNOWN = 0
uint8 COLOR_RED = 1
uint8 COLOR_BLUE = 2

std_msgs/Header header

uint8 control_mode            # 当前电控云台控制模式
uint8 robot_color             # 本车红蓝方标志 (1=红方打蓝, 2=蓝方打红)

float64[4] imu_quat           # 云台 IMU 姿态四元数 [x, y, z, w]，从 gimbal_pitch_link 到 world
float32 yaw_imu_rad           # 云台 IMU 世界系绝对航向角 (rad, 逆时针左转为正)
float32 pitch_imu_rad         # 云台 IMU 世界系绝对仰角 (rad, 抬头向上为正)
float32 roll_imu_rad          # 云台 IMU 横滚角 (rad)

float32 yaw_vel_rad_s         # 云台 IMU Yaw 角速度 (rad/s)
float32 pitch_vel_rad_s       # 云台 IMU Pitch 角速度 (rad/s)

float32 big_yaw_encoder_rad   # 大 Yaw 相对底盘编码器转角 (rad)
float32 small_yaw_encoder_rad # 小 Yaw 相对大 Yaw 编码器转角 (rad)
float32 bullet_speed_mps      # 最新一发 17mm 弹丸实测初速 (m/s，未发射时默认 23.5)
