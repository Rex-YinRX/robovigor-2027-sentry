# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：整车旋转中心建模的 3D EKF 反小陀螺状态估计基线 (robot_ekf.py)
【代码要求与目的】
  在惯性世界系下估计敌方机器人的底盘中心位置、平移速度、旋转角速度与装甲板半径，
  对外提供 predict_center_at() 与 predict_armors_at() 供火控层预判未来装甲板位置。
【现有问题与队员思考方向】
  当前仅实现了匀角速、简单阈值判别 ±90° 换板的基础骨架：
  1. 当敌方采用正弦变速小陀螺或急停变向时，固定过程噪声 Q 会导致滞后或超调；
  2. 单帧 PnP 法向角跳变时，如何防止误触发换板导致旋转中心偏移？请在 rm_aim_sim 中观察并改进。
================================================================================
"""
from dataclasses import dataclass
import math
from typing import List, Optional

import numpy as np


def wrap_rad(angle: float) -> float:
    """将任意弧度角归一化至 (-pi, +pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class PredictedArmor:
    """未来 (t + t_fly) 时刻单块候选装甲板的世界系位置与法向角。"""

    plate_index: int
    pos_world_m: np.ndarray     # shape (3,)
    yaw_world_rad: float        # 外法线世界航向角 (-pi, pi]
    radius_m: float


class RobotSpinEKF:
    """9 维整车旋转中心 3D EKF 反小陀螺状态估计器。"""

    def __init__(
        self,
        armor_num: int = 4,
        default_radius_m: float = 0.25,
        min_radius_m: float = 0.18,
        max_radius_m: float = 0.36,
        max_lost_sec: float = 0.35,
        q_pos: float = 0.05,
        q_vel: float = 8.0,
        q_yaw: float = 0.08,
        q_vyaw: float = 25.0,
        q_radius: float = 0.001,
        r_xyz: float = 0.0025,
        r_yaw: float = 0.02,
    ) -> None:
        self.armor_num = int(armor_num)
        self.step_angle = 2.0 * math.pi / self.armor_num
        self.default_radius_m = float(default_radius_m)
        self.min_radius_m = float(min_radius_m)
        self.max_radius_m = float(max_radius_m)
        self.max_lost_sec = float(max_lost_sec)

        self.q_pos = float(q_pos)
        self.q_vel = float(q_vel)
        self.q_yaw = float(q_yaw)
        self.q_vyaw = float(q_vyaw)
        self.q_radius = float(q_radius)
        self.r_xyz = float(r_xyz)
        self.r_yaw = float(r_yaw)

        self.x = np.zeros(9, dtype=np.float64)
        self.P = np.eye(9, dtype=np.float64)
        self.another_r = self.default_radius_m
        self.dz_pair = 0.0

        self.initialized = False
        self.lost_sec = 0.0
        self.tracked_frames = 0
        self.target_id = 0

    def reset(self) -> None:
        self.x.fill(0.0)
        self.P = np.eye(9, dtype=np.float64)
        self.another_r = self.default_radius_m
        self.dz_pair = 0.0
        self.initialized = False
        self.lost_sec = 0.0
        self.tracked_frames = 0
        self.target_id = 0

    def init_from_armor(
        self, pos_world_m: np.ndarray, armor_yaw_rad: float, target_id: int = 3
    ) -> None:
        """由首帧单块装甲板观测反推敌车初始旋转中心 (xc = xa - r*cos(yaw))。"""
        xa, ya, za = [float(v) for v in pos_world_m]
        r0 = self.default_radius_m
        xc = xa - r0 * math.cos(armor_yaw_rad)
        yc = ya - r0 * math.sin(armor_yaw_rad)

        self.x = np.array([xc, 0.0, yc, 0.0, za, 0.0, armor_yaw_rad, 0.0, r0], dtype=np.float64)
        self.P = np.diag([0.05, 2.0, 0.05, 2.0, 0.02, 1.0, 0.08, 6.0, 0.01]).astype(np.float64)
        self.another_r = r0
        self.dz_pair = 0.0
        self.initialized = True
        self.lost_sec = 0.0
        self.tracked_frames = 1
        self.target_id = int(target_id)

    def _predict_step(self, dt: float) -> None:
        dt = float(np.clip(dt, 1e-4, 0.2))
        F = np.eye(9, dtype=np.float64)
        F[0, 1] = dt
        F[2, 3] = dt
        F[4, 5] = dt
        F[6, 7] = dt

        Q = np.zeros((9, 9), dtype=np.float64)
        for p_idx, v_idx, q_p, q_v in (
            (0, 1, self.q_pos, self.q_vel),
            (2, 3, self.q_pos, self.q_vel),
            (4, 5, self.q_pos * 0.5, self.q_vel * 0.3),
            (6, 7, self.q_yaw, self.q_vyaw),
        ):
            Q[p_idx, p_idx] = q_p * dt + (dt**3) * q_v / 3.0
            Q[p_idx, v_idx] = 0.5 * (dt**2) * q_v
            Q[v_idx, p_idx] = 0.5 * (dt**2) * q_v
            Q[v_idx, v_idx] = q_v * dt
        Q[8, 8] = self.q_radius * dt

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.x[8] = float(np.clip(self.x[8], self.min_radius_m, self.max_radius_m))

    @staticmethod
    def _h_and_jacobian(x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """计算非线性观测预测 h(x) 与解析雅可比矩阵 H = dh/dx (4x9)。"""
        xc, _, yc, _, za, _, yaw, _, r = x
        cy = math.cos(yaw)
        sy = math.sin(yaw)

        hx = np.array([xc + r * cy, yc + r * sy, za, yaw], dtype=np.float64)
        H = np.zeros((4, 9), dtype=np.float64)
        # xa = xc + r*cos(yaw)
        H[0, 0] = 1.0
        H[0, 6] = -r * sy
        H[0, 8] = cy
        # ya = yc + r*sin(yaw)
        H[1, 2] = 1.0
        H[1, 6] = r * cy
        H[1, 8] = sy
        # za = za
        H[2, 4] = 1.0
        # yaw = yaw
        H[3, 6] = 1.0
        return hx, H

    def update(
        self,
        pos_world_m: Optional[np.ndarray],
        armor_yaw_rad: Optional[float],
        dt: float,
        target_id: int = 3,
    ) -> bool:
        """执行单帧 EKF 预测与装甲板观测融合（自动处理小陀螺 ±90° 换板）。"""
        if pos_world_m is None or armor_yaw_rad is None:
            if not self.initialized:
                return False
            self.lost_sec += max(0.0, float(dt))
            if self.lost_sec > self.max_lost_sec:
                self.reset()
                return False
            self._predict_step(dt)
            return True

        z_xyz = np.asarray(pos_world_m, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(z_xyz)) or not math.isfinite(armor_yaw_rad):
            return self.initialized

        if not self.initialized:
            self.init_from_armor(z_xyz, float(armor_yaw_rad), target_id=target_id)
            return True

        self._predict_step(dt)

        # 寻找与当前测量法向角最接近的整车第 k 块装甲板 (k in 0..3)
        yaw_pred = float(self.x[6])
        best_k = 0
        min_ang_err = float("inf")
        for k in range(self.armor_num):
            cand_yaw = yaw_pred + k * self.step_angle
            err = abs(wrap_rad(float(armor_yaw_rad) - cand_yaw))
            if err < min_ang_err:
                min_ang_err = err
                best_k = k

        # 检查空间位置跳变距离是否属于同一辆敌车（> 1.2m 说明切换到了另一台敌车）
        cand_yaw_ref = yaw_pred + best_k * self.step_angle
        cand_r = self.another_r if (best_k % 2 == 1) else float(self.x[8])
        expected_xy = np.array(
            [self.x[0] + cand_r * math.cos(cand_yaw_ref), self.x[2] + cand_r * math.sin(cand_yaw_ref)]
        )
        if float(np.linalg.norm(z_xyz[:2] - expected_xy)) > 1.2:
            self.init_from_armor(z_xyz, float(armor_yaw_rad), target_id=target_id)
            return True

        # 若发生了 ±90° 相邻装甲板跳变，平滑切换状态参考角与对称轴半径/高度差
        if best_k != 0:
            self.x[6] = yaw_pred + best_k * self.step_angle
            if self.armor_num == 4 and (best_k % 2 == 1):
                prev_z = float(self.x[4])
                self.x[4] = float(z_xyz[2])
                self.dz_pair = prev_z - float(z_xyz[2])
                self.x[8], self.another_r = self.another_r, float(self.x[8])

        # 将观测角度连续展开至 x[6] 邻域，避免 ±pi 边界数值撕裂
        cont_yaw_meas = float(self.x[6]) + wrap_rad(float(armor_yaw_rad) - float(self.x[6]))
        z_vec = np.array([z_xyz[0], z_xyz[1], z_xyz[2], cont_yaw_meas], dtype=np.float64)

        hx, H = self._h_and_jacobian(self.x)
        dist = max(0.5, float(np.linalg.norm(z_xyz)))
        # 测距噪声随距离平方自适应放大
        R = np.diag([self.r_xyz, self.r_xyz, self.r_xyz * 1.2, self.r_yaw * (1.0 + 0.08 * dist)]).astype(
            np.float64
        )

        y = z_vec - hx
        y[3] = wrap_rad(float(y[3]))

        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        I9 = np.eye(9, dtype=np.float64)
        I_KH = I9 - K @ H

        self.x = self.x + K @ y
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        # 物理边界硬约束保护，杜绝任何奇异发散
        self.x[8] = float(np.clip(self.x[8], self.min_radius_m, self.max_radius_m))
        self.x[7] = float(np.clip(self.x[7], -18.0, 18.0))
        if not np.all(np.isfinite(self.x)):
            self.init_from_armor(z_xyz, float(armor_yaw_rad), target_id=target_id)
            return True

        self.lost_sec = 0.0
        self.tracked_frames += 1
        self.target_id = int(target_id)
        return True

    def predict_center_at(self, dt_ahead: float) -> np.ndarray:
        """预测未来 dt_ahead 秒后的敌车整车旋转中心三维世界坐标。"""
        dt_ahead = max(0.0, float(dt_ahead))
        return np.array(
            [
                self.x[0] + self.x[1] * dt_ahead,
                self.x[2] + self.x[3] * dt_ahead,
                self.x[4] + self.x[5] * dt_ahead,
            ],
            dtype=np.float64,
        )

    def predict_armors_at(self, dt_ahead: float) -> List[PredictedArmor]:
        """预测未来 dt_ahead 秒后敌车全部 4 块旋转小装甲板的三维世界坐标与外法线朝向。"""
        dt_ahead = max(0.0, float(dt_ahead))
        xc_p = float(self.x[0] + self.x[1] * dt_ahead)
        yc_p = float(self.x[2] + self.x[3] * dt_ahead)
        za_p = float(self.x[4] + self.x[5] * dt_ahead)
        yaw_p = float(self.x[6] + self.x[7] * dt_ahead)

        plates: List[PredictedArmor] = []
        for k in range(self.armor_num):
            ang = wrap_rad(yaw_p + k * self.step_angle)
            rk = self.another_r if (self.armor_num == 4 and k % 2 == 1) else float(self.x[8])
            zk = (za_p + self.dz_pair) if (self.armor_num == 4 and k % 2 == 1) else za_p
            pos = np.array([xc_p + rk * math.cos(ang), yc_p + rk * math.sin(ang), zk], dtype=np.float64)
            plates.append(PredictedArmor(plate_index=k, pos_world_m=pos, yaw_world_rad=ang, radius_m=rk))
        return plates

    @property
    def center_position(self) -> np.ndarray:
        return np.array([self.x[0], self.x[2], self.x[4]], dtype=np.float64)

    @property
    def center_velocity(self) -> np.ndarray:
        return np.array([self.x[1], self.x[3], self.x[5]], dtype=np.float64)

    @property
    def v_yaw_rad_s(self) -> float:
        return float(self.x[7])

    @property
    def radius_m(self) -> float:
        return float(self.x[8])
