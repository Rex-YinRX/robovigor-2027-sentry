# `models/` —— 跨平台推理权重与类别映射仓

> **Git 红线提醒**：本目录**仅允许**提交轻量化跨平台 `.onnx` 模型（建议 `< 25 MB`）与 `.yaml` 配置文件！**严禁**提交与特定 GPU/JetPack 版本强绑定的 TensorRT `.engine` 文件或庞大的训练检查点 `.pt` 文件（已被根目录 `.gitignore` + GitHub CI 双重拦截）。

## 1. 当前权重清单

| 文件路径 | 格式与输入尺寸 | 用途说明 |
| :--- | :--- | :--- |
| `armor_detector/best_256n_legacy2026.onnx` | ONNX (`1×3×256×256`) | 从 `RV_Autoaim_2026` 迁移的一期轻量过渡模型（12MB），配合 `lightbar_refiner.py` 提取灯条四角点即可无车验证全链路 |
| `armor_detector/armor_pose_2027.onnx` *(待 12 月中旬更新)* | ONNX (`1×3×416×416`) | 2027 点阵屏小装甲板到货实拍后训练的 YOLOv8/v11-Pose 四角点回归模型 |
| `armor_detector/labels_2027.yaml` | YAML | 2027 3V3（1号重装 / 3号步兵 / 7号哨兵）类别映射与目标击打优先级配置 |

## 2. 在 Orin Nano（JetPack 6.2.1）上一键编译 `.engine`

拉取代码上车后，在 `vision` 容器内执行以下命令即可将 `.onnx` 编译为本机最优 FP16 TensorRT 引擎（耗时约 2~4 分钟，生成的 `.engine` 保存在同目录但被 Git 忽略）：

```bash
bash scripts/build_trt_engine.sh models/armor_detector/best_256n_legacy2026.onnx
```
