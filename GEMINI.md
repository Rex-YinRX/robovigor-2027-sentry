# Antigravity 项目开发指引 (`robovigor-2027-sentry`)

> **定位**：2027 赛季 RMUL 3V3 全自主哨兵机器人主仓库（双 Jetson Orin Nano 8GB / JetPack 6.2.1 / ROS 2 Humble / `ROS_DOMAIN_ID=1`）。其中 `rv_*` 通用包与导航解耦，可复用至步兵与重装。

---

## 1. 上下文读取与省 Token 纪律（最高优先级）

1. **按路由表直达，禁止全仓盲扫**：先根据下方“模块速查表”定位目标包，仅读取相关的 `README.md`、YAML 配置与核心源码，避免无目标的全仓 `find`/`grep`。
2. **禁止读取大体积/低信息密度文件**：切勿读取 `.dae`/`.stl`/`.pgm`/`.onnx`/`.rviz`、`tools/cad_import/vendor/`、`docs/team_questionnaire.md` 等（已写入 `.antigravityignore`），除非用户明确要求。
3. **文档按需加载**：不要一次性读完 `docs/` 下全部文档；改自瞄只看 `docs/autoaim_architecture.md`，改导航只看 `docs/navigation_architecture.md`，改决策只看 `docs/decision_architecture.md`，改通信只看 `docs/serial_protocol.md`。

---

## 2. 双板架构与模块速查表

### Nano-A 自瞄板 (`192.168.10.1`)
| 包/目录 | 职责 | 关键入口文件 |
| :--- | :--- | :--- |
| `src/rv_camera/` | 大恒相机采集 / 视频流回放 | `rv_camera/camera_node.py`, `galaxy_driver.py`, `config/sentry_camera.yaml` |
| `src/rv_autoaim/` | 装甲板检测 → PnP → 3D EKF → 弹道/火控 | `rv_autoaim/autoaim_node.py`, `detectors/`, `pnp/`, `trackers/robot_ekf.py`, `ballistics/`, `solver/aim_and_fire_solver.py`, `config/sentry_autoaim.yaml` |
| `src/rv_serial/` (云台端) | `0xA5` 串口协议与云台板通信 | `rv_serial/protocol.py`, `gimbal_bridge_node.py`, `config/serial_params.yaml` |

### Nano-B 导航与决策板 (`192.168.10.2`)
| 包/目录 | 职责 | 关键入口文件 |
| :--- | :--- | :--- |
| `src/sentry_description/` | 整车 URDF、大小 Yaw/双雷达 TF 树 | `config/frames.yaml`, `urdf/sentry.urdf.xacro`, `launch/sentry_description.launch.py` |
| `src/sentry_sensors/` | Mid-360S + Odin1 Lite 双雷达驱动启动 | `config/dual_lidar.yaml`, `mid360s_config.json`, `launch/dual_lidar.launch.py` |
| `src/sentry_perception/` | 双雷达随大 Yaw 旋转的 TF 点云融合与滤波 | `sentry_perception/cloud_fusion_node.py`, `config/perception_filter.yaml`, `sentry_pointcloud_to_scan.yaml` |
| `src/sentry_localization/` | Point-LIO 里程计 + 开局重定位 | `sentry_localization/relocalizer_node.py`, `config/point_lio_mid360.yaml`, `icp_relocalization.yaml` |
| `src/sentry_navigation/` | Nav2 (`Theta* + MPPI Omni`)、禁区地图、`twist_mux` | `config/nav2_omni_mppi.yaml`, `twist_mux.yaml`, `launch/navigation.launch.py` |
| `src/sentry_decision/` | `py_trees` 行为树战术决策（纯 Python） | `sentry_decision/decision_node.py`, `blackboard.py`, `trees/rmul_3v3_tree.py`, `config/strategy_rmul2027.yaml` |
| `src/rv_serial/` (底盘端) | 底盘速度下发 + 裁判系统/大 Yaw 编码器上传 | `rv_serial/chassis_bridge_node.py`, `protocol.py` |

### 公共接口、总启动、仿真与工具
| 目录 | 职责 | 关键文件 |
| :--- | :--- | :--- |
| `src/rv_interfaces/` | 全系统共用 5 个 ROS 2 `.msg`（跨板：`ArmorTarget`, `SentryVisionCtrl`） | `msg/*.msg` |
| `src/sentry_bringup/` | 双板实车总启动入口 | `launch/nano_a_vision.launch.py`, `nano_b_sentry.launch.py` |
| `src/sentry_sim/` | Gazebo 2027 赛场 + 物理插件 + 虚拟裁判台 | `launch/sim_nav_decision.launch.py`, `scripts/mock_referee_panel.py` |
| `sim/rm_aim_sim/` | 视觉组 3D 自瞄共享内存仿真桥接 | `rm_aim_sim_bridge.py` |
| `tools/` | 标定 (`camera_calibration`)、禁区生成 (`map_editor`)、虚拟串口 (`virtual_serial`)、CAD 导出 (`cad_import`) | 各子目录 `README.md` |
| `assets/` & `models/` | 机械外参表、ONNX 权重与类别配置 | `assets/robot_cad/extrinsics_sheet.yaml`, `models/armor_detector/labels_2027.yaml` |

---

## 3. 目录权限与工程红线

- **队长专属（未经用户明确要求，严禁修改）**：`docker/`、`scripts/host/`、`scripts/flight_recorder.sh`、`.github/`、`.gitignore`。
  - 如需新增 Python/ROS 2 依赖，**不要改 Dockerfile**，改为提醒用户在 PR 说明中申报。
- **谨慎修改（改动前须提示跨模块/电控同步）**：`src/rv_interfaces/`、`src/rv_serial/rv_serial/protocol.py`、`src/sentry_description/config/frames.yaml`、`assets/robot_cad/extrinsics_sheet.yaml`。
- **严禁入库产物**：不得保留或提交 `build/`、`install/`、`log/`、`__pycache__/`、`*.engine`、`*.pt`、`*.bag`、`*.log`；代码中不得硬编码本机绝对路径（如 `/home/<user>/...`）。
- **2027 规则硬约束（编码时默认遵守）**：
  - 全自主 0 操作手、无多机通信；固定 750 发弹药；17mm 初速上限 25 m/s（默认目标 23.5 m/s）；全场为点阵发光小装甲板。
  - 复活后进入“虚弱状态”，必须最高优先级回己方补给区刷 RFID 解虚弱并回血。
  - 隧道净高 250/270mm 不可通行，敌方补给区为禁区；赛时禁用 Wi-Fi/蓝牙。

---

## 4. 常用验证命令速查

- **Python 语法快速检查**（对应 CI 检查项）：
  ```bash
  python3 -m py_compile <modified_file.py>
  ```
- **导航 & 决策本地仿真（Docker `dev-sim` 内）**：
  ```bash
  colcon build --symlink-install && source install/setup.bash
  ros2 launch sentry_sim sim_nav_decision.launch.py robot_color:=red
  ros2 run sentry_sim mock_referee_panel.py
  ```
- **串口虚拟联调**：见 `tools/virtual_serial/README.md`（`socat` + `virtual_mcu_emulator.py`）。
- **视觉 3D 仿真联调**：见 `sim/rm_aim_sim/README.md`（`rm_aim_sim_bridge.py`）。
