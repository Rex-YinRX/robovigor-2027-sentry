# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：2027 RMUL 3V3 哨兵行为树全局共享黑板数据字典 (blackboard.py)
运行平台：Nano-B (192.168.10.2) / PC 仿真与单元测试
数据来源：
  1. /referee/state  (RefereeState) : 裁判系统比赛阶段、血量、热量、750发余弹、虚弱、RFID、受击板
  2. /autoaim/target (ArmorTarget)  : Nano-A 跨网线传来的锁敌状态与敌车三维距离/转速
  3. /odom 或 TF(map->base_footprint) : 哨兵当前在赛场 12m x 8m 坐标系中的自身位姿 (x, y, yaw)
输出意图缓冲（由 decision_node 在每拍 10Hz tick 结束后统一对外发布）：
  - nav_goal_xy_yaw / cancel_nav    : Nav2 导航目标点或取消标志
  - spin_gear                       : 0=关, 1=低速移动陀螺, 2=高速变速防反瞄陀螺
  - referee_halt                    : True 时以最高优先级 100 向 twist_mux 发零速锁死底盘
  - tactical_twist_xy               : 42mm 受击瞬间的紧急侧向规避速度 (发往 /cmd_vel_tactical)
  - vision_ctrl                     : 跨网线发往 Nano-A 的禁火 / 受击转头 / 扫描 / 射频限流指令
================================================================================
"""
from dataclasses import dataclass, field
import math
from typing import Dict, Optional, Tuple


@dataclass
class TacticalWaypointSet:
    """红蓝方对应的关键平地战术坐标点 (map 系 FLU, [x, y, yaw])。"""

    own_supply_zone: Tuple[float, float, float] = (1.25, 6.75, 0.0)
    central_zone: Tuple[float, float, float] = (6.00, 4.00, 0.0)
    central_orbit_a: Tuple[float, float, float] = (5.45, 4.45, 0.0)
    central_orbit_b: Tuple[float, float, float] = (6.55, 3.55, 0.0)


@dataclass
class VisionCtrlCommand:
    """将要跨网线发往 Nano-A (/decision/vision_ctrl) 的控制快照。"""

    force_ceasefire: bool = True
    enable_scan: bool = False
    scan_center_yaw_rad: float = 0.0
    scan_amplitude_rad: float = math.pi
    scan_speed_rad_s: float = 1.6
    force_turn_to_hurt: bool = False
    hurt_target_yaw_rad: float = 0.0
    max_fire_rate_hz: int = 0


@dataclass
class SentryBlackboard:
    """行为树全部条件节点与动作节点共享的唯一实时状态载体。"""

    # ---- 运行时钟与配置 ----
    now_sec: float = 0.0
    robot_color: str = "red"
    waypoints: TacticalWaypointSet = field(default_factory=TacticalWaypointSet)

    retreat_hp_threshold: int = 120
    heal_resume_hp: int = 385
    supply_arrival_radius_m: float = 0.45
    central_arrival_radius_m: float = 0.55
    hurt_reaction_duration_sec: float = 3.5
    evade_42mm_duration_sec: float = 1.0
    evade_lateral_speed_mps: float = 1.4
    scan_speed_rad_s: float = 1.6

    total_ammo_budget: int = 750
    heat_limit: int = 260
    heat_ceasefire_threshold: int = 230
    heat_throttle_threshold: int = 180
    long_range_throttle_dist_m: float = 5.0
    endgame_remain_time_s: int = 60

    # ---- 裁判系统实时输入 (/referee/state) ----
    game_progress: int = 0                  # 4 = IN_MATCH
    stage_remain_time_s: int = 300
    current_hp: int = 400
    max_hp: int = 400
    shooter_heat: int = 0
    shooter_heat_limit: int = 260
    projectile_allowance_17mm: int = 750
    chassis_buffer_energy_j: float = 60.0
    is_weakened: bool = False               # 2027 新规：复活虚弱状态，必须刷补给区 RFID 解除！
    is_invincible: bool = False
    shooter_power_on: bool = True
    chassis_power_on: bool = True
    rfid_own_supply_zone: bool = False
    rfid_central_zone: bool = False
    central_zone_status: int = 0
    own_control_score: int = 600
    enemy_control_score: int = 600

    # ---- 受击事件记忆 ----
    last_hurt_sec: float = -100.0
    last_hurt_armor_id: int = 255           # 0=前, 1=左(+90°), 2=后(180°), 3=右(-90°)
    last_hurt_type: int = 0                 # 1=17mm(20HP), 2=42mm重装炮(200HP)

    # ---- 自身定位与 Nano-A 跨网线敌情 ----
    pose_x: float = 1.25
    pose_y: float = 6.75
    pose_yaw: float = 0.0
    enemy_locked: bool = False
    enemy_target_id: int = 0
    enemy_distance_m: float = 0.0
    enemy_omega_rad_s: float = 0.0

    # ---- 内部状态滞回记忆 ----
    is_retreating_for_heal: bool = False
    active_branch: str = "Standby_Or_Dead"

    # ---- 本拍行为树输出指令（由 decision_node 统一执行发布） ----
    nav_goal: Optional[Tuple[float, float, float]] = None
    cancel_nav: bool = False
    referee_halt: bool = True
    spin_gear: int = 0
    tactical_vx: float = 0.0
    tactical_vy: float = 0.0
    vision_ctrl: VisionCtrlCommand = field(default_factory=VisionCtrlCommand)

    # 供外部注入 Nav2 取消/发点回调（无 ROS 单元测试时为 None，只检查黑板字段即可）
    nav_dispatch_hook: Optional[object] = None

    def load_strategy_dict(self, cfg: Dict, color_override: Optional[str] = None) -> None:
        """从 strategy_rmul2027.yaml 加载战术阈值与红/蓝坐标点。"""
        params = cfg.get("decision_node", {}).get("ros__parameters", cfg)
        color = (color_override or params.get("robot_color", self.robot_color)).lower()
        self.robot_color = "blue" if color == "blue" else "red"

        wp_all = params.get("waypoints", {}).get(self.robot_color, {})
        if wp_all:
            self.waypoints = TacticalWaypointSet(
                own_supply_zone=tuple(float(v) for v in wp_all.get("own_supply_zone", self.waypoints.own_supply_zone)),
                central_zone=tuple(float(v) for v in wp_all.get("central_zone", self.waypoints.central_zone)),
                central_orbit_a=tuple(float(v) for v in wp_all.get("central_orbit_a", self.waypoints.central_orbit_a)),
                central_orbit_b=tuple(float(v) for v in wp_all.get("central_orbit_b", self.waypoints.central_orbit_b)),
            )

        surv = params.get("survival", {})
        self.retreat_hp_threshold = int(surv.get("retreat_hp_threshold", self.retreat_hp_threshold))
        self.heal_resume_hp = int(surv.get("heal_resume_hp", self.heal_resume_hp))
        self.supply_arrival_radius_m = float(surv.get("supply_arrival_radius_m", self.supply_arrival_radius_m))
        self.central_arrival_radius_m = float(surv.get("central_arrival_radius_m", self.central_arrival_radius_m))

        comb = params.get("combat", {})
        self.hurt_reaction_duration_sec = float(comb.get("hurt_reaction_duration_sec", self.hurt_reaction_duration_sec))
        self.evade_42mm_duration_sec = float(comb.get("evade_42mm_duration_sec", self.evade_42mm_duration_sec))
        self.evade_lateral_speed_mps = float(comb.get("evade_lateral_speed_mps", self.evade_lateral_speed_mps))
        self.scan_speed_rad_s = float(comb.get("scan_speed_rad_s", self.scan_speed_rad_s))

        ammo = params.get("ammo_and_heat", {})
        self.total_ammo_budget = int(ammo.get("total_ammo_budget", self.total_ammo_budget))
        self.heat_limit = int(ammo.get("heat_limit", self.heat_limit))
        self.heat_ceasefire_threshold = int(ammo.get("heat_ceasefire_threshold", self.heat_ceasefire_threshold))
        self.heat_throttle_threshold = int(ammo.get("heat_throttle_threshold", self.heat_throttle_threshold))
        self.long_range_throttle_dist_m = float(ammo.get("long_range_throttle_dist_m", self.long_range_throttle_dist_m))
        self.endgame_remain_time_s = int(ammo.get("endgame_remain_time_s", self.endgame_remain_time_s))

    def dist_to(self, waypoint: Tuple[float, float, float]) -> float:
        return math.hypot(self.pose_x - waypoint[0], self.pose_y - waypoint[1])

    def hurt_world_yaw_rad(self) -> float:
        """根据受击装甲板 ID (0=前, 1=左+90°, 2=后180°, 3=右-90°) 推算世界系来袭方向。"""
        offset_map = {0: 0.0, 1: 0.5 * math.pi, 2: math.pi, 3: -0.5 * math.pi}
        ang = self.pose_yaw + offset_map.get(self.last_hurt_armor_id, 0.0)
        return math.atan2(math.sin(ang), math.cos(ang))

    def compute_fire_rate_limit_hz(self) -> Tuple[bool, int]:
        """
        结合 750 发不可买弹余量与 260 热量上限，返回 (是否允许开火, 最大射频 Hz; 0=不限频)。
        """
        if self.projectile_allowance_17mm <= 0 or not self.shooter_power_on:
            return False, 0
        if self.shooter_heat >= self.heat_ceasefire_threshold:
            return False, 0
        if self.shooter_heat >= self.heat_throttle_threshold:
            return True, 4
        # 5 分钟 (300s) 共 750 发 -> 平均 2.5 发/秒；最后 60s 放开火力
        if self.stage_remain_time_s > self.endgame_remain_time_s:
            expected_reserve = int(self.total_ammo_budget * (self.stage_remain_time_s / 300.0) * 0.75)
            if self.projectile_allowance_17mm < expected_reserve or self.enemy_distance_m > self.long_range_throttle_dist_m:
                return True, 5
        return True, 0
