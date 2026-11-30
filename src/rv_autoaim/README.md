# `rv_autoaim` —— 传统自瞄核心算法包（视觉组主开发目录）

- **运行位置**：哨兵 Nano-A (`192.168.10.1`)；改 YAML 参数即可原样迁至单板步兵 (`infantry_autoaim.yaml`) 与重装 (`heavy_autoaim.yaml`)。
- **架构详解**：[`docs/autoaim_architecture.md`](../../docs/autoaim_architecture.md)
- **本地 3D 闭环仿真调试**：使用 [`sim/rm_aim_sim/`](../../sim/rm_aim_sim/README.md) 连接开源 `rm_aim_sim` 调试全链路。

---

## 一、子目录职责与接口红线

```text
rv_autoaim/
├── detectors/                  # [视觉检测] 输入 BGR8 图 -> 输出 ArmorDetection 列表 (四角点 [TL,TR,BR,BL] + 颜色 + 编号)
│   ├── base_detector.py        # 统一输出接口（禁止随意改动字段名，否则下游 PnP 会断）
│   ├── yolo_detector.py        # 神经网络推理封装
│   └── lightbar_refiner.py     # ROI 内传统灯条角点提取与灭灯尸体过滤
├── pnp/pose_solver.py          # [位姿解算] 输入像素四角点 + IMU 四元数 -> 输出惯性世界系 3D 坐标与法向角
├── trackers/                   # [状态预测] 输入世界系离散观测 -> 输出平滑位置、速度与小陀螺旋转状态
│   ├── kalman_cv.py            # 基础保底：3D 匀速卡尔曼滤波
│   └── robot_ekf.py            # 进阶主力：整车旋转中心建模的 3D EKF 反小陀螺
├── ballistics/projectile_solver.py # [弹道解算] 修正了旧代码 12m/s 错误，采用 23.5m/s 初速 + 风阻迭代 + 枪口外参补偿
├── solver/aim_and_fire_solver.py   # [火控决策] 串联飞行时间超前预测、选板与开火门限，响应 Nano-B 跨板指令
├── monitor/web_monitor.py      # [网页监控] 轻量 Flask MJPEG 推流 (http://192.168.10.1:5000)
└── autoaim_node.py             # ROS 2 节点主循环入口
```

---

## 二、现有基线代码的问题与队员改进方向（请自己思考方案）

1. **检测层 (`detectors/`) —— 2027 点阵屏适配与 Orin Nano TensorRT 部署**：
   - **问题**：2026 旧权重 (`best_256n_legacy2026.onnx`) 只输出水平矩形框且针对旧版静态贴纸训练，面对 2027 **主动发光点阵屏幕**极易漏检或分类错误；同时当前推理仅用 `onnxruntime` 作基线，且 `lightbar_refiner.py` 采用固定亮度阈值，遇到赛场地面反光或高速模糊时角点容易抖动。
   - **思考方向**：12 月中旬点阵屏到货后，是直接训四关键点 Pose 模型回归四角点，还是用检测框结合更鲁棒的灯条几何配对？在 Orin Nano 8GB 上如何用原生 TensorRT API 直接跑 FP16 `.engine` 把推理压进 `3 ms` 以内？如何可靠区分“战亡灭灯尸体”避免浪费 750 发定额子弹？
2. **PnP 解算 (`pnp/pose_solver.py`) —— 中远距离平面翻转歧义与抖动**：
   - **问题**：单块小装甲板（`135×55mm`）在 `4m` 以外像素占比很小，2D 角点 1~2 像素的抖动就会引起 `solvePnP` 测距跳变甚至装甲板法向角正负翻转（IPPE 双解跳变）。
   - **思考方向**：思考如何利用装甲板已知的固定仰倾角几何约束或结合上一帧跟踪器状态来抑制姿态翻转。
3. **反小陀螺跟踪与火控 (`trackers/robot_ekf.py` & `solver/`)**：
   - **问题**：当前 `robot_ekf.py` 与 `aim_and_fire_solver.py` 仅给出了标准匀角速圆周运动骨架和简单角度窗口，当敌方开启**变速小陀螺**、长短轴不等半径底盘发生 `90°` 换板跳变、或云台电机存在机电滞后时，容易出现打在装甲板边缘脱靶。
   - **思考方向**：在 `rm_aim_sim` 中观察换板瞬间的状态跳变，思考协方差矩阵怎么调、选板提前量怎么补偿云台响应延迟，才能兼顾高命中率与射频。
