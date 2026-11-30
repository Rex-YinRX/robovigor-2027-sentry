# `tools/map_editor/` —— 2027 RMUL 3V3 赛场禁区与矮隧道 Keepout 掩码生成工具

全向轮哨兵严格执行**平地防卡死 + 零违规**导航策略，使用本脚本可一键生成 `0.02 m/px` 的静态栅格地图及红/蓝双视角 `Keepout Filter` 掩码：

```bash
python3 tools/map_editor/generate_rmul2027_maps.py
```

自动涂黑封锁的三大禁区（输出至 `src/sentry_navigation/maps/rmul_2027/keepout/`）：
1. **敌方补给禁区**（`2.5m × 2.0m` 并向外额外膨胀 `0.20m` 安全裕度，杜绝入内 `>3s` 吃黄牌断电扣 60 血）；
2. **两侧 `250mm` 净高矮隧道口与内部**（哨兵整车高 `>400mm`，绝对不可误入）；
3. **两侧 `200mm` 高地台面与连接斜坡口**（全向轮不爬坡，保证中央控制区 `3m × 3m` 与平地巡逻通道 100% 畅通）。
