#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：将本仓库 `src/rv_autoaim` 算法直接接入外部 `rm_aim_sim` (Godot) 共享内存闭环调试
运行平台：视觉组队员个人电脑 (Linux, /dev/shm/rm_aim_sim_<channel>)
参考资料：
  - rm_aim_sim 协议定义：~/rm_aim_sim/docs/protocol.md
  - rm_aim_sim 官方示例：~/rm_aim_sim/tools/control_demo.py

【队员接入要求与思考提示】
  1. 本脚本是连接仿真器与 `src/rv_autoaim` 的唯一适配层；所有针对仿真器坐标系、FOV 内参的适配
     都必须限制在本文件内，严禁为了迁就仿真器去篡改 `src/rv_autoaim` 的右手系 FLU 标准！
  2. 请对照你本地克隆的 `rm_aim_sim/docs/protocol.md` 中 `frame`、`feedback`、`control` 的
     最新二进制字节布局与握手序号规则，完善下方 `ShmChannelClient` 的 `read_frame_and_state()`
     与 `write_control()`。
================================================================================
"""
import argparse
import mmap
from pathlib import Path
import struct
import time
from typing import Optional, Tuple

import numpy as np

from rv_autoaim.ballistics.projectile_solver import ProjectileSolver
from rv_autoaim.detectors.yolo_detector import YoloArmorDetector
from rv_autoaim.pnp.pose_solver import ArmorPoseSolver
from rv_autoaim.solver.aim_and_fire_solver import TraditionalAimSolver
from rv_autoaim.trackers.robot_ekf import RobotSpinEKF


class ShmChannelClient:
    """
    `/dev/shm/rm_aim_sim_<channel>/` 共享内存读写封装骨架。
    请视觉组同学对照 `rm_aim_sim/docs/protocol.md` 核对具体文件名、头部握手 seq 与 struct 格式。
    """

    def __init__(self, channel: str = "default") -> None:
        self.shm_dir = Path(f"/dev/shm/rm_aim_sim_{channel}")
        if not self.shm_dir.exists():
            raise FileNotFoundError(
                f"未找到共享内存目录 {self.shm_dir}！请先启动仿真器：./run.sh -- --remote"
            )
        self._last_frame_seq = -1

    def read_frame_and_state(
        self,
    ) -> Optional[Tuple[np.ndarray, Tuple[float, float, float, float], float, float, float]]:
        """
        从共享内存读取最新一帧 BGR 图像与云台反馈状态。
        期望返回：(bgr_frame, imu_quat_xyzw, current_yaw_rad, current_pitch_rad, bullet_speed_mps)
        若当前无新帧可读则返回 None。
        """
        # 提示：对照 rm_aim_sim/tools/control_demo.py 打开对应 mmap 文件解析帧头序号、宽高像素与四元数，
        # 注意检查仿真器输出的是 RGB 还是 BGR，以及四元数顺序是 (x,y,z,w) 还是 (w,x,y,z)。
        raise NotImplementedError("请对照 rm_aim_sim/docs/protocol.md 映射 frame 与 feedback 共享内存段")

    def write_control(self, yaw_target_rad: float, pitch_target_rad: float, fire: int) -> None:
        """将解算出的目标绝对角 (rad) 与开火指令写入 control 共享内存段。"""
        _ = (mmap, struct, yaw_target_rad, pitch_target_rad, fire)
        raise NotImplementedError("请对照 rm_aim_sim/docs/protocol.md 打包写入 control 共享内存段")


def main() -> None:
    parser = argparse.ArgumentParser(description="Bridge rv_autoaim with ForgetWW520/rm_aim_sim")
    parser.add_argument("--channel", type=str, default="default", help="rm_aim_sim shm channel name")
    parser.add_argument("--enemy-color", choices=["red", "blue"], default="blue")
    args = parser.parse_args()

    client = ShmChannelClient(channel=args.channel)
    enemy_color_id = 1 if args.enemy_color == "red" else 2

    # 实例化与 Nano-A 实车完全一致的 src/rv_autoaim 算法组件（注意按虚拟相机 FOV 调整 camera_matrix）
    detector = YoloArmorDetector()
    pose_solver = ArmorPoseSolver()
    ekf = RobotSpinEKF()
    projectile = ProjectileSolver(bullet_speed_default_mps=23.5)
    aim_solver = TraditionalAimSolver(projectile_solver=projectile)

    last_ts = time.perf_counter()
    print(f"[rm_aim_sim_bridge] Attached to /dev/shm/rm_aim_sim_{args.channel}, running loop...")

    while True:
        sample = client.read_frame_and_state()
        if sample is None:
            time.sleep(0.001)
            continue

        frame, imu_quat, cur_yaw, cur_pitch, bullet_speed = sample
        now = time.perf_counter()
        dt = max(1e-4, now - last_ts)
        last_ts = now

        projectile.update_measured_speed(bullet_speed)
        dets = detector.detect(frame, enemy_color_id=enemy_color_id)

        best_pose = pose_solver.solve(dets[0].corners_px, imu_quat) if dets else None
        ekf.update(
            best_pose.pos_world_m if best_pose is not None else None,
            best_pose.armor_yaw_world_rad if best_pose is not None else None,
            dt,
        )
        cmd = aim_solver.solve_ekf(ekf, cur_yaw, cur_pitch, now)
        client.write_control(cmd.yaw_target_rad, cmd.pitch_target_rad, cmd.fire)


if __name__ == "__main__":
    main()
