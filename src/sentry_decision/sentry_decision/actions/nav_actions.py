# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：Nav2 目标点下发、到点驻守与紧急取消导航动作节点 (nav_actions.py)
运行平台：Nano-B (192.168.10.2) / PC 仿真与单元测试
交互方式：写入 SentryBlackboard 的 nav_goal / cancel_nav / referee_halt，
         由 decision_node 统一异步调用 Nav2 `/navigate_to_pose` Action 与 `/cmd_vel_referee_halt`。
================================================================================
"""
from py_trees.behaviour import Behaviour
from py_trees.common import Status

from sentry_decision.blackboard import SentryBlackboard


class HoldAndCancelNavAction(Behaviour):
    """取消任何正在执行的 Nav2 路径并在需要时拉高裁判禁动零速锁。"""

    def __init__(
        self,
        bb: SentryBlackboard,
        branch_tag: str,
        referee_halt: bool = False,
        name: str = "HoldAndCancelNav",
    ) -> None:
        super().__init__(name)
        self.bb = bb
        self.branch_tag = branch_tag
        self.referee_halt = bool(referee_halt)

    def update(self) -> Status:
        self.bb.active_branch = self.branch_tag
        self.bb.nav_goal = None
        self.bb.cancel_nav = True
        self.bb.referee_halt = self.referee_halt
        self.bb.tactical_vx = 0.0
        self.bb.tactical_vy = 0.0
        self.feedback_message = f"halt={self.referee_halt}"
        return Status.SUCCESS


class NavigateToZoneAction(Behaviour):
    """
    向指定战术区域（own_supply_zone / central_zone）持续下发 Nav2 目标点；
    到达半径内后自动切换为原地驻守（或由上层开启小陀螺），返回 SUCCESS 以便继续执行后续动作节点。
    """

    def __init__(
        self,
        bb: SentryBlackboard,
        zone_key: str,
        branch_tag: str,
        name: str = "NavigateToZone",
    ) -> None:
        super().__init__(name)
        self.bb = bb
        self.zone_key = zone_key
        self.branch_tag = branch_tag

    def update(self) -> Status:
        self.bb.active_branch = self.branch_tag
        self.bb.referee_halt = False
        self.bb.tactical_vx = 0.0
        self.bb.tactical_vy = 0.0

        if self.zone_key == "own_supply_zone":
            target = self.bb.waypoints.own_supply_zone
            arrived = self.bb.rfid_own_supply_zone or (
                self.bb.dist_to(target) <= self.bb.supply_arrival_radius_m
            )
        elif self.zone_key == "central_zone":
            target = self.bb.waypoints.central_zone
            arrived = self.bb.rfid_central_zone or (
                self.bb.dist_to(target) <= self.bb.central_arrival_radius_m
            )
        else:
            target = self.bb.waypoints.central_zone
            arrived = self.bb.dist_to(target) <= 0.50

        if arrived:
            self.bb.nav_goal = None
            self.bb.cancel_nav = True
            self.feedback_message = f"Arrived at {self.zone_key}"
        else:
            self.bb.nav_goal = target
            self.bb.cancel_nav = False
            self.feedback_message = f"Moving to {self.zone_key} ({target[0]:.2f}, {target[1]:.2f})"
        return Status.SUCCESS
