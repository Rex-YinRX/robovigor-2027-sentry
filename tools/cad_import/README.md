# `tools/cad_import/` —— 机械 CAD 网格简化与外参提取工具

迁移自老学长 `robovigor/sentry_ws/tools/`，用于把机械组交付到 `assets/robot_cad/step/` 的 SolidWorks 总装模型简化为不含细碎螺丝的轻量 `.dae` / `.stl` 网格，输出至 `src/sentry_description/`：

- `import_sentry_cad.py` / `import_navigation_visuals.py`：从 `.SLDASM` 导出底盘、云台与全向轮组网格；
- `smooth_navigation_visuals.py` / `simplify_visuals.py`：网格减面与法向平滑，生成 `.dae`；
- `sentry_frames.py` / `sentry_wheels.py`：提取雷达安装坐标写入 `src/sentry_description/config/frames.yaml`。
