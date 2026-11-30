# ==============================================================================
# SentryVisionCtrl.msg —— Nano-B (sentry_decision) -> Nano-A (rv_autoaim) 跨网线控制
# 作用：由行为树跨网线指挥 Nano-A 禁火、受击快速转头索敌、巡逻扫描扇区及射频节流。
# 解耦保证：当 rv_autoaim 迁移至单板步兵/重装时，无此话题输入自动处于默认自由索敌模式！
# ==============================================================================

std_msgs/Header header

bool force_ceasefire            # 强制禁火（未开赛 / 战亡 / 复活虚弱未解 / 热量逼近红线）
bool enable_scan                # 无视觉锁敌目标时是否执行主动扇区/环视扫描
float32 scan_center_yaw_rad     # 扫描中心世界系航向角 (rad)
float32 scan_amplitude_rad      # 扫描半幅角 (rad，如 pi 表示 360° 环视)
float32 scan_speed_rad_s        # 扫描角速度 (rad/s)

bool force_turn_to_hurt         # 盲区受击瞬间强制云台大 Yaw 快速转向受击装甲板方向索敌
float32 hurt_target_yaw_rad     # 受击装甲板对应的世界系目标航向角 (rad)

uint8 max_fire_rate_hz          # 750 发余弹与热量管控允许的最大连发射频 (Hz，0 表示不限频)
