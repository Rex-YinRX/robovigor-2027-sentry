# `sentry_decision` —— 2027 RMUL 3V3 哨兵全自主战术行为树包（决策组）

- **运行位置**：Nano-B (`192.168.10.2`)，100% Python (`py_trees`) 实现，10Hz Tick。
- **架构文档**：[`docs/decision_architecture.md`](../../docs/decision_architecture.md)
- **本地联调**：在 `Dockerfile.dev` 容器内启动 `ros2 launch sentry_sim sim_nav_decision.launch.py`，另一终端运行 `ros2 run sentry_sim mock_referee_panel.py` 注入开赛、扣血、虚弱等事件。

## 目录结构与职责
- `blackboard.py`：汇总裁判系统状态、自身坐标与 Nano-A 跨网线敌情；
- `conditions/game_conditions.py`：未开赛/战亡、复活虚弱、残血撤退、受击判断节点；
- `actions/`：Nav2 目标点下发、小陀螺档位切换、跨网线控制 Nano-A (`SentryVisionCtrl`) 动作节点；
- `trees/rmul_3v3_tree.py`：组装 5 条基础优先级分支；
- `config/strategy_rmul2027.yaml`：坐标点、血量阈值与余弹/热量参数。

## 现有基线的问题与队员改进方向（请自己思考设计）
1. **中央控制区“站桩活靶子”问题**：当前第 5 分支到达 `(6.0, 4.0)` 后只是原地停住转小陀螺，一旦敌方重装装好 42mm 巨炮（一炮 200 血！），定点站桩极易被预判秒杀。请思考如何在 `3m × 3m` 控制区内设计不规则微机动或掩体卡视野走位。
2. **分支高频切换引起的震荡**：当血量在阈值边缘波动或受击状态刚结束时，无记忆 `Selector` 可能导致导航目标反复切换。思考如何引入合理的冷却时间或状态锁。
3. **比分落后/领先与残局博弈**：双方初始 `600` 控制度，战亡一次扣 `10` 分。当比赛最后 60 秒微弱领先 vs 落后时，残血阈值 (`120 HP`) 和 750 发余弹倾泻策略应该如何动态调整？
