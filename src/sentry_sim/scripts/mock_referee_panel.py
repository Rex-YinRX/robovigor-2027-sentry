#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：2027 RMUL 3V3 虚拟裁判系统交互联调面板 (mock_referee_panel.py)
运行平台：PC 本地仿真环境 (Dockerfile.dev / sentry_sim)
发布话题：/referee/state (rv_interfaces/msg/RefereeState, 10Hz)
订阅话题：/odom          (nav_msgs/msg/Odometry) —— 自动依据哨兵实时坐标判定是否踩中
                                                   己方补给区 RFID 卡（解虚弱 + 100HP/s 回血）
                                                   与中央控制区 (3m x 3m) RFID 卡！
交互命令（终端键入后回车）：
  start   : 切换至正式开赛 (game_progress=4, 300s 倒计时)
  stop    : 切换至未开赛/停机待命 (game_progress=0)
  hit17   : 模拟后装甲板遭 17mm 击中 (-20 HP, hurt_armor=2, hurt_type=1)
  hit42   : 模拟左侧装甲板遭重装 42mm 巨炮击中 (-200 HP, hurt_armor=1, hurt_type=2)
  lowhp   : 将血量直接设为 100 HP（测试分支 3 残血撤退回泉水）
  die     : 模拟战亡 (HP=0) -> 5 秒读条后自动以 80 HP + 虚弱状态 (is_weakened=True) 复活！
  weaken  : 立即模拟复活“虚弱状态” (80 HP, is_weakened=True, 锁枪不可占点)
  heat    : 将热量拉高至 245（测试 260 热量防锁枪停火保护）
  status  : 打印当前虚拟裁判全部字段状态
  quit    : 退出面板
================================================================================
"""
import sys
import threading

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

from rv_interfaces.msg import RefereeState


class MockRefereePanelNode(Node):
    """支持自动 RFID 踩卡检测、100HP/s 补给回血与 2027 复活虚弱机制的虚拟裁判模拟器。"""

    def __init__(self) -> None:
        super().__init__("mock_referee_panel")
        self.declare_parameter("robot_color", "red")
        color_str = str(self.get_parameter("robot_color").value).lower()

        self.robot_color = 2 if color_str == "blue" else 1
        self.game_progress = 0
        self.stage_remain_time_s = 300.0
        self.current_hp = 400.0
        self.max_hp = 400
        self.shooter_heat = 0.0
        self.projectile_allowance_17mm = 750
        self.chassis_buffer_energy_j = 60.0
        self.is_weakened = False
        self.is_invincible = False
        self.revive_countdown_s = 0.0
        self.own_control_score = 600
        self.enemy_control_score = 600

        self.hurt_ticks = 0
        self.hurt_armor_id = 255
        self.hurt_type = 0

        self.robot_x = 1.25 if self.robot_color == 1 else 10.75
        self.robot_y = 6.75 if self.robot_color == 1 else 1.25

        self._lock = threading.Lock()
        self._pub = self.create_publisher(RefereeState, "/referee/state", 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_timer(0.1, self._on_tick)  # 10 Hz

        self.get_logger().info(
            "MockRefereePanel started! Type 'start', 'hit17', 'hit42', 'lowhp', 'die', 'weaken', 'heat', 'status', 'stop'."
        )

    def _on_odom(self, msg: Odometry) -> None:
        with self._lock:
            self.robot_x = float(msg.pose.pose.position.x)
            self.robot_y = float(msg.pose.pose.position.y)

    def _in_own_supply_zone(self) -> bool:
        if self.robot_color == 1:  # 红方补给区 [0.0, 2.5] x [6.0, 8.0]
            return 0.0 <= self.robot_x <= 2.5 and 6.0 <= self.robot_y <= 8.0
        # 蓝方补给区 [9.5, 12.0] x [0.0, 2.0]
        return 9.5 <= self.robot_x <= 12.0 and 0.0 <= self.robot_y <= 2.0

    def _in_central_zone(self) -> bool:
        return 4.5 <= self.robot_x <= 7.5 and 2.5 <= self.robot_y <= 5.5

    def _on_tick(self) -> None:
        dt = 0.1
        with self._lock:
            in_supply = self._in_own_supply_zone()
            in_central = self._in_central_zone()

            if self.game_progress == 4:
                self.stage_remain_time_s = max(0.0, self.stage_remain_time_s - dt)
                if self.stage_remain_time_s <= 0.0:
                    self.game_progress = 5

            # 热量按 30/s 自然冷却
            self.shooter_heat = max(0.0, self.shooter_heat - 30.0 * dt)

            # 战亡 5 秒读条自动复活 -> 20% 血 (80 HP) + 30s 无敌 + “虚弱状态”
            if self.current_hp <= 0.0 and self.revive_countdown_s > 0.0:
                self.revive_countdown_s = max(0.0, self.revive_countdown_s - dt)
                if self.revive_countdown_s <= 0.0:
                    self.current_hp = 80.0
                    self.is_weakened = True
                    self.is_invincible = True
                    self.get_logger().warn("[MockRef] 哨兵已复活！进入【虚弱状态 (80 HP)】，等待回补给区刷 RFID 卡！")

            # 踩中己方补给区 RFID 卡：立即解除虚弱 + 100 HP/s 回满血
            if in_supply and self.current_hp > 0.0:
                if self.is_weakened:
                    self.is_weakened = False
                    self.get_logger().info("[MockRef] 检测到己方补给区 RFID 卡 -> 虚弱状态已解除！")
                self.current_hp = min(float(self.max_hp), self.current_hp + 100.0 * dt)

            msg = RefereeState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.robot_color = self.robot_color
            msg.game_progress = self.game_progress
            msg.stage_remain_time_s = int(self.stage_remain_time_s)
            msg.current_hp = int(self.current_hp)
            msg.max_hp = self.max_hp
            msg.shooter_heat = int(self.shooter_heat)
            msg.shooter_heat_limit = 260
            msg.shooter_cooling_rate = 30
            msg.projectile_allowance_17mm = self.projectile_allowance_17mm
            msg.chassis_buffer_energy_j = float(self.chassis_buffer_energy_j)
            msg.is_weakened = self.is_weakened
            msg.is_invincible = self.is_invincible
            msg.shooter_power_on = self.current_hp > 0.0 and not self.is_weakened
            msg.chassis_power_on = self.current_hp > 0.0
            msg.rfid_own_supply_zone = in_supply
            msg.rfid_central_zone = in_central
            msg.central_zone_status = 1 if (in_central and not self.is_weakened) else 0
            msg.own_control_score = self.own_control_score
            msg.enemy_control_score = self.enemy_control_score

            if self.hurt_ticks > 0:
                msg.hurt_detected = True
                msg.hurt_armor_id = self.hurt_armor_id
                msg.hurt_type = self.hurt_type
                self.hurt_ticks -= 1
            else:
                msg.hurt_detected = False
                msg.hurt_armor_id = 255
                msg.hurt_type = 0

        self._pub.publish(msg)

    def handle_command(self, cmd: str) -> bool:
        c = cmd.strip().lower()
        with self._lock:
            if c == "start":
                self.game_progress = 4
                self.stage_remain_time_s = 300.0
                self.current_hp = 400.0
                self.is_weakened = False
                print("[MockRef] -> 比赛开始 (IN_MATCH, 300s, 400 HP)")
            elif c == "stop":
                self.game_progress = 0
                print("[MockRef] -> 比赛暂停/未开赛")
            elif c == "hit17":
                self.current_hp = max(0.0, self.current_hp - 20.0)
                self.hurt_armor_id = 2
                self.hurt_type = 1
                self.hurt_ticks = 3
                if self.current_hp <= 0.0:
                    self.revive_countdown_s = 5.0
                print(f"[MockRef] -> 后装甲受 17mm 击中! HP={int(self.current_hp)}")
            elif c == "hit42":
                self.current_hp = max(0.0, self.current_hp - 200.0)
                self.hurt_armor_id = 1
                self.hurt_type = 2
                self.hurt_ticks = 3
                if self.current_hp <= 0.0:
                    self.revive_countdown_s = 5.0
                print(f"[MockRef] -> 左装甲遭重装 42mm 击中! HP={int(self.current_hp)}")
            elif c == "lowhp":
                self.current_hp = 100.0
                print("[MockRef] -> 血量设为 100 HP（应触发撤退回补给区）")
            elif c == "die":
                self.current_hp = 0.0
                self.revive_countdown_s = 5.0
                self.own_control_score = max(0, self.own_control_score - 10)
                print("[MockRef] -> 哨兵战亡！(-10 控制度, 5 秒后以虚弱态复活)")
            elif c == "weaken":
                self.game_progress = 4
                self.current_hp = 80.0
                self.is_weakened = True
                print("[MockRef] -> 立即进入复活【虚弱状态】(80 HP, 锁枪不可占点)")
            elif c == "heat":
                self.shooter_heat = 245.0
                print("[MockRef] -> 热量拉升至 245/260（应触发禁火保护）")
            elif c == "status":
                print(
                    f"[MockRef] progress={self.game_progress} hp={int(self.current_hp)} "
                    f"weak={self.is_weakened} heat={int(self.shooter_heat)} "
                    f"pose=({self.robot_x:.2f},{self.robot_y:.2f}) "
                    f"supply_rfid={self._in_own_supply_zone()} central_rfid={self._in_central_zone()}"
                )
            elif c in ("quit", "exit"):
                return False
            elif c:
                print("可用命令: start | stop | hit17 | hit42 | lowhp | die | weaken | heat | status | quit")
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockRefereePanelNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        if sys.stdin.isatty():
            while rclpy.ok():
                line = input("MockRef> ")
                if not node.handle_command(line):
                    break
        else:
            spin_thread.join()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
