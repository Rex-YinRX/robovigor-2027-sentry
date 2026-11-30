# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：2027 RMUL 3V3 哨兵 5 条核心优先级分支行为树拓扑组装 (rmul_3v3_tree.py)
运行平台：Nano-B (192.168.10.2) / PC 仿真与单元测试
根节点：Selector(name="RMUL2027_SentryRoot", memory=False) —— 每拍 10Hz 均从高优先级向低优先级重新仲裁：
  Priority 1 [Standby_Or_Dead]
    未开赛 / 战亡读条 -> 取消导航 + 裁判禁动零速锁 + 关闭陀螺 + 强制禁火
  Priority 2 [Clear_Weakened_State]   ★ 2027 新规最高优先级战备闭环 ★
    复活虚弱状态 (is_weakened=True，锁枪不可占点) -> 强制禁火 + 移动陀螺 + 紧急导航回己方补给区刷 RFID 卡
  Priority 3 [LowHP_Retreat_Heal]
    血量 < 120 HP (滞回至 >= 385 HP) -> 导航撤退回己方补给区 (100HP/s) + 移动陀螺 + 撤退防御射击
  Priority 4 [UnderAttack_Counter]
    盲区受击反馈 (或遭 42mm 重装炮击中) -> 高速变速陀螺 (+ 42mm 横向规避) + 跨网线指令 Nano-A 快速转头索敌
  Priority 5 [CentralZone_Capture_And_Combat]
    常态核心任务 -> 导航抢占中央控制区 (6.0, 4.0) [3m×3m] + 高速驻守小陀螺 + 750发余弹/260热量动态节流交战
================================================================================
"""
from py_trees.composites import Selector, Sequence
from py_trees.trees import BehaviourTree

from sentry_decision.actions.chassis_actions import SetChassisMotionAction, TacticalEvade42mmAction
from sentry_decision.actions.nav_actions import HoldAndCancelNavAction, NavigateToZoneAction
from sentry_decision.actions.vision_ctrl_actions import SetVisionCtrlAction
from sentry_decision.blackboard import SentryBlackboard
from sentry_decision.conditions.game_conditions import (
    IsGameNotActiveOrDead,
    IsLowHPNeedsHeal,
    IsRevivedWeakened,
    IsUnderAttackAndUnlocked,
)


def build_rmul_3v3_behavior_tree(bb: SentryBlackboard) -> BehaviourTree:
    """构建并返回完整的 2027 RMUL 3V3 哨兵 5 分支行为树实例。"""

    # 分支 1：未开赛 / 战亡待命
    branch_standby = Sequence(
        name="1_Standby_Or_Dead",
        memory=False,
        children=[
            IsGameNotActiveOrDead(bb),
            HoldAndCancelNavAction(bb, branch_tag="1_Standby_Or_Dead", referee_halt=True),
            SetChassisMotionAction(bb, spin_gear=0, name="SpinOff_Standby"),
            SetVisionCtrlAction(bb, mode="ceasefire_standby", name="Ceasefire_Standby"),
        ],
    )

    # 分支 2：复活“虚弱状态”强制回己方补给区刷 RFID 卡解虚弱
    branch_weakened = Sequence(
        name="2_Clear_Weakened_State",
        memory=False,
        children=[
            IsRevivedWeakened(bb),
            NavigateToZoneAction(
                bb, zone_key="own_supply_zone", branch_tag="2_Clear_Weakened_State", name="GoSupply_ClearWeakened"
            ),
            SetChassisMotionAction(bb, spin_gear=1, name="MoveSpin_ClearWeakened"),
            SetVisionCtrlAction(bb, mode="ceasefire_standby", name="Ceasefire_Weakened"),
        ],
    )

    # 分支 3：残血 (<120 HP) 保命撤退回泉水回满血 (100 HP/s)
    branch_low_hp = Sequence(
        name="3_LowHP_Retreat_Heal",
        memory=False,
        children=[
            IsLowHPNeedsHeal(bb),
            NavigateToZoneAction(
                bb, zone_key="own_supply_zone", branch_tag="3_LowHP_Retreat_Heal", name="GoSupply_Heal"
            ),
            SetChassisMotionAction(bb, spin_gear=1, name="MoveSpin_Retreat"),
            SetVisionCtrlAction(bb, mode="combat_engage", name="DefensiveFire_Retreat"),
        ],
    )

    # 分支 4：受击装甲板反馈快速转头索敌 + 变速小陀螺 (+ 42mm 紧急横向规避)
    branch_under_attack = Sequence(
        name="4_UnderAttack_Counter",
        memory=False,
        children=[
            IsUnderAttackAndUnlocked(bb),
            HoldAndCancelNavAction(bb, branch_tag="4_UnderAttack_Counter", referee_halt=False),
            TacticalEvade42mmAction(bb),
            SetVisionCtrlAction(bb, mode="turn_to_hurt", name="TurnToHurt_Counter"),
        ],
    )

    # 分支 5：中央控制区 (3m x 3m) 抢点驻守 + 750 发余弹/热量管控交战
    branch_central_combat = Sequence(
        name="5_CentralZone_Capture_And_Combat",
        memory=False,
        children=[
            NavigateToZoneAction(
                bb,
                zone_key="central_zone",
                branch_tag="5_CentralZone_Capture_And_Combat",
                name="GoCentral_Capture",
            ),
            SetChassisMotionAction(bb, spin_gear=2, name="VariableFastSpin_Combat"),
            SetVisionCtrlAction(bb, mode="combat_engage", name="Engage_AmmoThrottle"),
        ],
    )

    root = Selector(
        name="RMUL2027_SentryRoot",
        memory=False,
        children=[
            branch_standby,
            branch_weakened,
            branch_low_hp,
            branch_under_attack,
            branch_central_combat,
        ],
    )
    tree = BehaviourTree(root)
    tree.setup()
    return tree
