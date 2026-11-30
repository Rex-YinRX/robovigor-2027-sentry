# 整车 TF 坐标树规范 (`docs/frames_and_tf.md`)

> 整车所有三维几何变换严格遵循 **REP-103 / REP-105** 标准：
> - **机身与地图坐标系（FLU）**：`+X` 朝前，`+Y` 朝左，`+Z` 竖直向上；
> - **相机光学坐标系（RDF）**：`+X` 朝图像右侧，`+Y` 朝图像下方，`+Z` 沿光轴朝前。

---

## 一、全车 TF 树拓扑图

```mermaid
flowchart TD
    MAP["map (2027 RMUL 12m x 8m 赛场原点)"] -->|"ICP 重定位 relocalizer_node (10Hz)"| ODOM["odom (里程计连续起点)"]
    ODOM -->|"Mid-360S Point-LIO / Gazebo OmniDrive (50-100Hz)"| BFP["base_footprint (地平面投影 Z=0, Nav2 基准)"]
    BFP -->|"static z=+0.1123m"| BL["base_link (底盘几何中心)"]
    BL -->|"static"| CH["chassis_link (四全向轮车体)"]
    CH -->|"wheel_1..4_joint"| WH["wheel_1..4_link (X型45度四全向轮)"]
    CH -->|"gimbal_yaw_joint (大Yaw编码器 /joint_states 100Hz)"| GY["gimbal_yaw_link (大Yaw转台, 360度过滑环)"]

    GY -->|"static (frames.yaml)"| MID["mid360s_link (Livox Mid-360S)"]
    GY -->|"static (frames.yaml)"| OM["odin1_lite_mount_link (Odin 外壳)"]
    OM -->|"static (+41mm, +15mm, 0)"| OL["odin1_lite_link (Odin 出光面)"]
    GY -->|"small_yaw_joint (±45度)"| SY["small_yaw_link (小Yaw云台)"]
    SY -->|"static (frames.yaml)"| FC["front_camera_link (大恒相机 FLU)"]
    FC -->|"static rpy=(-pi/2, 0, -pi/2)"| FCO["front_camera_optical_frame (相机光学系 RDF)"]
```

---

## 二、各变换发布者与频率清单

| 父坐标系 → 子坐标系 | 类型 | 发布节点（真机 / 仿真） | 频率 | 关键工程说明 |
| :--- | :--- | :--- | :--- | :--- |
| `map → odom` | 动态 | `relocalizer_node` / 仿真静态零变换 | `10 Hz` | 消除里程计累计漂移，开局在启动区自动配准收敛 |
| `odom → base_footprint` | 动态 | `Point-LIO` / Gazebo `sentry_omni_drive` | `50~100 Hz` | 仅使用 Mid-360S + 内置 200Hz IMU，抗小陀螺高速自转 |
| `base_footprint → base_link` | 静态 | `robot_state_publisher` | `/tf_static` | `z = +0.11228833 m`（底盘中心离地高度） |
| `chassis_link → gimbal_yaw_link` | 动态 | `robot_state_publisher` 订阅 `/joint_states` | `100 Hz` | **双雷达点云投影命脉**：由 `chassis_bridge_node` 实时上传大 Yaw 编码器角 |
| `gimbal_yaw_link → mid360s_link` | 静态 | `robot_state_publisher` (`frames.yaml`) | `/tf_static` | CAD 标称 `xyz=(-0.157, 0.104, 0.222)`, `rpy=(-0.838, 0, 1.583)` |
| `gimbal_yaw_link → odin1_lite_link` | 静态 | `robot_state_publisher` (`frames.yaml`) | `/tf_static` | 经外壳与 TX 出光窗两级偏置定义，方便机械改支架只改外壳 |
| `front_camera_link → front_camera_optical_frame` | 静态 | `robot_state_publisher` | `/tf_static` | `R_FLU_FROM_OPT = [[0,0,1],[-1,0,0],[0,-1,0]]`，`det = +1` |
