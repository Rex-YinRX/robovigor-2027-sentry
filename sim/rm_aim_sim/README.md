# `sim/rm_aim_sim/` —— 视觉自瞄 3D 闭环仿真接入说明

在实车与 2027 点阵屏装甲板到货前，视觉组统一使用开源项目 **`rm_aim_sim`** 在本地电脑做带 3D 渲染画面的自瞄闭环调试：
- 开源仓库：https://github.com/ForgetWW520/rm_aim_sim
- 社区教程帖：https://bbs.robomaster.com/article/1971519

---

## 一、为什么用它？怎么跟本仓库配合？

`rm_aim_sim` 基于 Godot 4 渲染虚拟相机画面、小陀螺靶车、云台响应与弹道落点，**不依赖 ROS 或真实相机**，通过本机内存目录 `/dev/shm/rm_aim_sim_default/`（共享内存 IPC）收发数据。

本目录下的 `rm_aim_sim_bridge.py` 只做一件事：**从共享内存读图像和云台姿态 → 直接调用你在 `src/rv_autoaim/` 里写的算法类 → 把算出的 `(yaw, pitch, fire)` 写回共享内存**。这样你在电脑上调好的算法代码，提 PR 合入主仓后即可由队长直接拉到 Nano-A 小电脑上跑实车。

## 二、本地调试步骤

1. 在仓库外单独克隆并启动 `rm_aim_sim`（切记不要把 Godot 工程拷进本仓库！）：
   ```bash
   git clone https://github.com/ForgetWW520/rm_aim_sim.git ~/rm_aim_sim
   cd ~/rm_aim_sim && ./run.sh -- --remote
   ```
2. 对照 `~/rm_aim_sim/docs/protocol.md` 与 `~/rm_aim_sim/tools/control_demo.py`，补全本目录 `rm_aim_sim_bridge.py` 中的共享内存读写映射并启动：
   ```bash
   PYTHONPATH=src/rv_autoaim:src/rv_serial python3 sim/rm_aim_sim/rm_aim_sim_bridge.py --channel default
   ```

## 三、视觉组接入时需自行核对与思考的 3 个关键问题

1. **相机内参对齐**：`rm_aim_sim` 虚拟相机的分辨率和视场角（FOV）与实车 8mm 大恒镜头不同，若不把虚拟相机对应的内参矩阵 `K` 传入 `ArmorPoseSolver`，PnP 算出的距离会整体偏大或偏小。
2. **坐标系定义核对**：仔细阅读 `rm_aim_sim/docs/protocol.md`，核对它反馈的四元数/欧拉角正方向与本仓库唯一标准（FLU 右手系：Yaw 左转为正、Pitch 抬头为正）是否一致；若轴向不同，**只允许在 `rm_aim_sim_bridge.py` 桥接入口处做坐标转换，严禁去改 `src/rv_autoaim/` 内部的符号约定！**
3. **仿真与实车的边界**：仿真画面可用来调通 PnP、EKF 反小陀螺收敛、弹道抬枪和火控延迟，但仿真灯条不能替代 2027 主动发光点阵屏的真实曝光与纹理，模型训练仍须使用实拍数据。
