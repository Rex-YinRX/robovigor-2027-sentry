# sentry_description

哨兵整车模型包（Nano-B 真机与 PC 仿真共用）。TF 树与外参见 [docs/frames_and_tf.md](../../docs/frames_and_tf.md)。

- `urdf/chassis.xacro`：四全向轮 X 型底盘，新增 `base_footprint -> base_link`。
- `urdf/gimbal.xacro`：大 Yaw（360° 连续）、小 Yaw（±45°）。
- `urdf/sensors.xacro`：Mid-360S、Odin1 Lite、自瞄相机，外参读自 `config/frames.yaml`。
- `meshes/navigation/*.dae`：轻量显示网格（由 `tools/cad_import/` 生成）。
- 预览：`ros2 launch sentry_description sentry_description.launch.py rviz:=true preview_joints:=true`
