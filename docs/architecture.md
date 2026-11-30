# 总体系统架构设计 (`docs/architecture.md`)

> 本文档定义 `robovigor-2027-sentry` 双 NVIDIA Jetson Orin Nano 8GB（JetPack 6.2.1）的硬件拓扑、局域网网段、全系统 ROS 2 节点与话题全景流图、内存预算及三兵种代码复用迁移指南。

---

## 一、双板硬件分工与车内千兆局域网 IP 规划

车内放置 1 块巴掌大小的 **5 口千兆以太网交换机核心板**，所有计算节点与网口传感器通过网线直连构成独立静态子网 `192.168.10.0/24`，并由 `docker/cyclonedds.xml` 强制启用**静态对等单播**（关闭全网多播风暴，防止高密度激光点云冲垮 DDS 发现）。

| 交换机端口 | 设备名称 | 静态 IPv4 | 运行镜像 / 固件 | 核心职责 |
| :--- | :--- | :--- | :--- | :--- |
| **Port 1** | **Nano-A（自瞄板）** | `192.168.10.1` | `Dockerfile.jetson.vision` | 大恒采图、传统自瞄 (IPPE+3D EKF+23.5m/s弹道)、云台 STM32 串口 |
| **Port 2** | **Nano-B（导航决策板）** | `192.168.10.2` | `Dockerfile.jetson.nav` | 双雷达驱动、点云大Yaw融合、Point-LIO+ICP、Nav2 MPPI、行为树、底盘/裁判串口、黑匣子录包 |
| **Port 3** | **Livox Mid-360S** | `192.168.10.50` | Class I 激光雷达 | `360° × 59°` 全局点云 + 200Hz 内置 IMU（抗小陀螺定位主力 + 全向防撞） |
| **Port 4** | **Manifold Odin1 Lite** | `192.168.10.60` | Class I 激光雷达 | `120° × 90°` 前向高密度点云（近距离低矮障碍补盲） |
| **Port 5** | **赛前有线调试口** | `192.168.10.100` | 队员笔记本（临时） | 3 分钟准备阶段插线查看 Web Monitor (`192.168.10.1:5000`) / RViz，倒计时 30 秒离场前拔除 |

---

## 二、全系统 ROS 2 节点与 Topic / Action 全景数据流图

```mermaid
flowchart TB
    subgraph BoardA["Nano-A 自瞄视觉域 (192.168.10.1)"]
        N_CAM["camera_node (rv_camera)"]
        N_AIM["autoaim_node (rv_autoaim)"]
        N_GBridge["gimbal_bridge_node (rv_serial)"]
        N_CAM -->|"/camera/image_raw (200Hz)"| N_AIM
        N_GBridge -->|"/gimbal/state (IMU四元数+实测弹速)"| N_AIM
        N_AIM -->|"/autoaim/gimbal_cmd (绝对角+前馈+fire)"| N_GBridge
    end

    subgraph BoardB["Nano-B 感知定位导航决策域 (192.168.10.2)"]
        N_LIDAR["dual_lidar (sentry_sensors)"]
        N_DESC["robot_state_publisher (sentry_description)"]
        N_FUSE["cloud_fusion_node (sentry_perception)"]
        N_SCAN["pointcloud_to_laserscan"]
        N_LOC["Point-LIO + relocalizer_node"]
        N_NAV["Nav2: Theta* + MPPI(Omni) + Keepout"]
        N_MUX["twist_mux (四级速度仲裁)"]
        N_DEC["decision_node (py_trees 10Hz)"]
        N_CBridge["chassis_bridge_node (rv_serial)"]
        N_BAG["flight_recorder (黑匣子循环录包)"]

        N_LIDAR -->|"/mid360s/points + /manifold/.../cloud/raw"| N_FUSE
        N_LIDAR -->|"/livox/lidar + /livox/imu"| N_LOC
        N_CBridge -->|"/joint_states (大Yaw编码器)"| N_DESC
        N_DESC -->|"/tf (大Yaw实时旋转)"| N_FUSE
        N_FUSE -->|"/perception/obstacle_cloud"| N_SCAN
        N_FUSE -->|"/perception/obstacle_cloud"| N_NAV
        N_SCAN -->|"/scan (360度)"| N_NAV
        N_LOC -->|"TF: map -> odom -> base_footprint"| N_NAV
        N_CBridge -->|"/referee/state (10-20Hz)"| N_DEC
        N_DEC -->|"Action: /navigate_to_pose"| N_NAV
        N_NAV -->|"/cmd_vel_nav (Prio 10)"| N_MUX
        N_DEC -->|"/cmd_vel_tactical (Prio 50)"| N_MUX
        N_DEC -->|"/cmd_vel_referee_halt (Prio 100)"| N_MUX
        N_MUX -->|"/cmd_vel"| N_CBridge
        N_DEC -->|"/chassis/spin_gear (0/1/2)"| N_CBridge
        N_CBridge -.-> N_BAG
        N_DEC -.-> N_BAG
    end

    N_AIM ==>|"跨网线 /autoaim/target (轻量化 3D 敌情)"| N_DEC
    N_DEC ==>|"跨网线 /decision/vision_ctrl (禁火/转头/扫描/限频)"| N_AIM
```

---

## 三、Jetson Orin Nano 8GB (JetPack 6.2.1) 共享内存预算分配

Orin Nano 8GB 的 RAM 由 CPU 与 GPU 共同共享，本架构通过**双板物理隔离 + 零 PyTorch 运行时 + 车端跳过 Gazebo**，确保单板常驻内存留有充足安全裕度（防止 OOM 死机）：

| 板卡 | 常驻进程内存预算 | 总计占用 | 安全余量 | 关键优化手段 |
| :--- | :--- | :--- | :--- | :--- |
| **Nano-A** | Linux+Docker (`~1.0G`) + `rv_camera` (`~0.3G`) + `rv_autoaim` TensorRT FP16 (`~1.2G`) + `rv_serial` (`~0.1G`) | **`~2.6 GB`** | `~5.4 GB` | 彻底剥离 `torch`/`ultralytics` 运行时；Bayer 转码按消费跳过 |
| **Nano-B** | Linux+Docker (`~1.0G`) + 双雷达驱动 (`~0.5G`) + `Point-LIO & ICP` (`~1.1G`) + `Nav2 MPPI` (`~1.2G`) + `py_trees` (`~0.2G`) | **`~4.0 GB`** | `~4.0 GB` | `Dockerfile.jetson.nav` 跳过 `sentry_sim` 与视觉依赖；融合点云体素降采样至 `0.04m` |

---

## 四、三兵种通用包迁移指南（步兵 / 重装零重构复用）

新建 `robovigor-2027-infantry` 或 `robovigor-2027-heavy` 仓库时：
1. 原封不动拷贝 `src/rv_interfaces`、`src/rv_camera`、`src/rv_autoaim`、`src/rv_serial` 与 `docker/Dockerfile.jetson.vision`。
2. 步兵将 `ROS_DOMAIN_ID` 设为 `2`，启动参数指向 `src/rv_autoaim/config/infantry_autoaim.yaml`；单板无 Nano-B 发送 `/decision/vision_ctrl` 时，`autoaim_node` 默认处于自由锁敌模式直接闭环。
3. 重装将 `ROS_DOMAIN_ID` 设为 `3`，启动参数指向 `src/rv_autoaim/config/heavy_autoaim.yaml`（默认 42mm 弹速 `15.6 m/s`），后续可按 [`docs/future_rl_autoaim_plan.md`](future_rl_autoaim_plan.md) 继承 `BaseAimAndFireSolver` 挂载 `ResidualRLAimSolver`。
