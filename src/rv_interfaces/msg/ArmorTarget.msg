# ==============================================================================
# ArmorTarget.msg —— Nano-A (rv_autoaim) -> Nano-B (sentry_decision) 跨网线感知消息
# 作用：将 Nano-A EKF 估计的敌方三维世界系状态实时同步给 Nano-B 行为树（低带宽 < 120B/帧）
# ==============================================================================

std_msgs/Header header

bool locked                         # 是否稳定锁定有效发光敌方装甲板
uint8 target_id                     # 2027 3V3 目标编号：1=重装, 3=步兵, 7=哨兵, 0=未知
uint8 armor_color                   # 检测到的装甲板灯条颜色：1=红, 2=蓝

geometry_msgs/Point position_world  # 敌车旋转中心(或当前装甲板)在惯性世界系下的三维坐标 (m)
geometry_msgs/Vector3 velocity_world# 敌车在惯性世界系下的平移线速度 [vx, vy, vz] (m/s)

float32 target_yaw_rad              # 当前主装甲板法向朝向角 (rad)
float32 target_v_yaw_rad_s          # 敌车整车小陀螺自转角速度 omega (rad/s，|omega|>2.5 视为开陀螺)
float32 radius_m                    # EKF 估计的敌车旋转半径 r (m，典型 0.20 ~ 0.32)
float32 distance_m                  # 目标距离本车相机的水平距离 (m)
float32 confidence                  # 视觉检测置信度 [0.0, 1.0]
