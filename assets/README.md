# `assets/` —— 机械图纸与标定资产归档区

本目录含 `COLCON_IGNORE`，不参与代码编译，用于存放硬件与算法对齐的源头参数：

- `robot_cad/extrinsics_sheet.yaml`：机械组测量的整车尺寸、轮距半径、双雷达安装位姿、相机与枪口偏移记录表。修改后须同步更新 `src/sentry_description/config/frames.yaml` 与 `src/rv_autoaim/config/sentry_autoaim.yaml`。
- `robot_cad/step/`：本地存放 SolidWorks / STEP 总装原件（大文件已被 `.gitignore` 忽略，需要重导 URDF 网格时使用 `tools/cad_import/` 处理）。
- 2027 RMUL 3V3 官方 `12m × 8m` 场地尺寸参数参考见 `src/sentry_sim/worlds/models/rmul_2027/meshes/field_stats.json`。
- `calibration_boards/`：相机标定棋盘格图纸存放说明。
