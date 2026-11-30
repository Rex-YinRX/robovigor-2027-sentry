# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：跨千兆网线向 Nano-A 发送视觉战术管控指令动作节点 (vision_ctrl_actions.py)
运行平台：Nano-B -> (Ethernet /decision/vision_ctrl) -> Nano-A (rv_autoaim)
管控模式：
  - ceasefire_standby : 未开赛 / 战亡 / 复活虚弱未解 -> 强制禁火、关闭主动扫描
  - turn_to_hurt      : 盲区受击 -> 强制大 Yaw 转向受击装甲板方向索敌（同时按余弹/热量管控开火）
  - combat_engage     : 正常抢点/撤退防御 -> 无目标 360° 环视扫描，锁敌时按 750 发余弹与 260 热量动态节流
================================================================================
"""
import math

from py_trees.behaviour import Behaviour
from py_trees.common import Status

from sentry_decision.blackboard import SentryBlackboard, VisionCtrlCommand


class SetVisionCtrlAction(Behaviour):
    """根据当前战术分支向黑板写入 SentryVisionCtrl 跨板指令。"""

    def __init__(self, bb: SentryBlackboard, mode: str, name: str = "SetVisionCtrl") -> None:
        super().__init__(name)
        self.bb = bb
        self.mode = mode

    def update(self) -> Status:
        if self.mode == "ceasefire_standby":
            self.bb.vision_ctrl = VisionCtrlCommand(
                force_ceasefire=True,
                enable_scan=False,
                force_turn_to_hurt=False,
                max_fire_rate_hz=0,
            )
            self.feedback_message = "CEASEFIRE (standby/weakened)"
            return Status.SUCCESS

        fire_allowed, max_hz = self.bb.compute_fire_rate_limit_hz()

        if self.mode == "turn_to_hurt":
            hurt_yaw = self.bb.hurt_world_yaw_rad()
            self.bb.vision_ctrl = VisionCtrlCommand(
                force_ceasefire=not fire_allowed,
                enable_scan=False,
                force_turn_to_hurt=not self.bb.enemy_locked,
                hurt_target_yaw_rad=hurt_yaw,
                max_fire_rate_hz=max_hz,
            )
            self.feedback_message = f"TURN_TO_HURT yaw={hurt_yaw:+.2f}rad, fire_ok={fire_allowed}, hz={max_hz}"
            return Status.SUCCESS

        # 默认：combat_engage（中央控制区驻守 / 撤退防御反击）
        self.bb.vision_ctrl = VisionCtrlCommand(
            force_ceasefire=not fire_allowed,
            enable_scan=not self.bb.enemy_locked,
            scan_center_yaw_rad=self.bb.pose_yaw,
            scan_amplitude_rad=math.pi,
            scan_speed_rad_s=self.bb.scan_speed_rad_s,
            force_turn_to_hurt=False,
            max_fire_rate_hz=max_hz,
        )
        self.feedback_message = f"COMBAT fire_ok={fire_allowed}, max_hz={max_hz}, scan={not self.bb.enemy_locked}"
        return Status.SUCCESS
