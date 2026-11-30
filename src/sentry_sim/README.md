# `sentry_sim` —— 2027 RMUL 3V3 PC 本地联合仿真与虚拟裁判包

本包整合了原 `sentry_map`（2027 RMUL 3V3 `12m × 8m` 赛场 Gazebo 模型）与 `sentry_sim`（四全向轮力矩插件、大 Yaw 稳定插件、Mid-360S + Odin1 Lite 双雷达仿真 Xacro），并新增 `mock_referee_panel.py` 虚拟裁判调试面板。

> **车端隔离说明**：`docker/Dockerfile.jetson.nav` 编译时通过 `--packages-skip sentry_sim` 自动跳过本包，不占用 Orin Nano 8GB 任何资源。

## 一键启动全栈导航 + 行为树仿真
```bash
# 终端 1：启动 Gazebo 赛场 + 仿真双雷达哨兵 + Nav2 MPPI(Omni) + 行为树
ros2 launch sentry_sim sim_nav_decision.launch.py robot_color:=red

# 终端 2：启动虚拟裁判面板，输入 start / lowhp / weaken / hit42 测试全部 5 条行为树分支
ros2 run sentry_sim mock_referee_panel.py
```
