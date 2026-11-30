# ==============================================================================
# RefereeState.msg —— 底盘下位机 (STM32) -> Nano-B (rv_serial/chassis_bridge)
# 对应串口下行报文：CMD_ID_REFEREE_STATE (0x0103)，推荐频率 10Hz ~ 20Hz
# 完整覆盖《RMUL 2027 比赛规则手册 V1.0.0》哨兵全自主决策全部关键字段：
#   - 血量上限 400 HP，底盘功率 100W (缓冲 60J)，17mm 热量上限 260 (冷却 30/s)
#   - 初始固定发弹量 750 发（局内不可买弹！）
#   - 战亡自动读条复活后进入“虚弱状态”（锁枪、不可占点），必须回己方补给区刷 RFID 卡解虚弱！
# ==============================================================================

uint8 PROGRESS_NOT_STARTED = 0
uint8 PROGRESS_PREPARE = 1
uint8 PROGRESS_SELF_CHECK_15S = 2
uint8 PROGRESS_COUNTDOWN_5S = 3
uint8 PROGRESS_IN_MATCH = 4
uint8 PROGRESS_SETTLING = 5

uint8 ZONE_NEUTRAL = 0
uint8 ZONE_OWN = 1
uint8 ZONE_ENEMY = 2
uint8 ZONE_CONTESTED = 3

uint8 HURT_NONE = 0
uint8 HURT_PROJECTILE_17MM = 1
uint8 HURT_PROJECTILE_42MM = 2
uint8 HURT_COLLISION_OR_PENALTY = 3

uint8 ARMOR_NONE = 255

std_msgs/Header header

uint8 robot_color                   # 1=红方(Red), 2=蓝方(Blue)
uint8 game_progress                 # 比赛阶段枚举 (4 = 正式比赛中 300s)
uint16 stage_remain_time_s          # 当前阶段剩余秒数 (0 ~ 300)

uint16 current_hp                   # 当前血量 (0 ~ 400，0 表示战亡读条中)
uint16 max_hp                       # 血量上限 (默认 400)
uint16 shooter_heat                 # 当前 17mm 枪口热量 (上限 260，>260 锁枪，>360 永久锁死)
uint16 shooter_heat_limit           # 枪口热量上限 (默认 260)
uint16 shooter_cooling_rate         # 每秒冷却值 (默认 30)
uint16 projectile_allowance_17mm    # 剩余允许发弹量 (初始固定 750 发，局内不可兑换增加)
float32 chassis_buffer_energy_j     # 底盘当前缓冲能量 (0.0 ~ 60.0 J，耗尽断电 5s)

bool is_weakened                    # 2027 新规：是否处于复活“虚弱状态”（必须回己方补给区刷 RFID 解除）
bool is_invincible                  # 是否处于复活 30s 无敌状态
bool shooter_power_on               # 裁判系统发射机构供电口是否上电
bool chassis_power_on               # 裁判系统底盘供电口是否上电

bool rfid_own_supply_zone           # 底盘 RFID 是否踩中己方补给区卡（解除虚弱 + 100HP/s 回血）
bool rfid_central_zone              # 底盘 RFID 是否踩中中央控制区 (3m x 3m)
bool rfid_own_highland_zone         # 底盘 RFID 是否踩中己方高地控制区

uint8 central_zone_status           # 中央控制区归属状态 (0=中立, 1=己方, 2=敌方, 3=争夺中)
uint16 own_control_score            # 己方剩余控制点数 (初始 600，先扣至 0 判负)
uint16 enemy_control_score          # 敌方剩余控制点数 (初始 600)

bool hurt_detected                  # 本周期是否发生受击扣血事件
uint8 hurt_armor_id                 # 受击装甲板编号 (0=前, 1=左, 2=后, 3=右, 255=无)
uint8 hurt_type                     # 扣血类型 (1=17mm扣20血, 2=42mm重装巨炮扣200血!)
