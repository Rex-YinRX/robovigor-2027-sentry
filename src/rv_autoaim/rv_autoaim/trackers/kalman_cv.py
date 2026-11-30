# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：惯性世界系 3D 匀速卡尔曼滤波器 (kalman_cv.py)
运行平台：Nano-A (自瞄板) / PC 离线仿真端（纯 NumPy 实现，零外部滤波库依赖）
状态向量 (6 维)：x = [px, vx, py, vy, pz, vz]^T  (单位: m, m/s，世界 FLU 系)
观测向量 (3 维)：z = [px, py, pz]^T             (由 IPPE PnP + 四元数世界变换给出)
用途说明：
  1. 修复旧仓 kalman_tracker.py 在图像像素平面滤波且主循环未调用的历史问题；
  2. 作为一期考核高可靠线性保底跟踪器，支持马氏距离野值剔除与短暂丢帧惯性外推。
================================================================================
"""
from typing import Optional

import numpy as np


class KalmanCV3D:
    """惯性世界系三维匀速 (Constant Velocity) 卡尔曼跟踪器。"""

    def __init__(
        self,
        q_pos: float = 0.04,
        q_vel: float = 6.0,
        r_xyz: float = 0.0025,
        max_lost_sec: float = 0.35,
        gate_chi2: float = 16.27,  # 3 自由度 99.9% 置信门限
    ) -> None:
        self.q_pos = float(q_pos)
        self.q_vel = float(q_vel)
        self.r_xyz = float(r_xyz)
        self.max_lost_sec = float(max_lost_sec)
        self.gate_chi2 = float(gate_chi2)

        self.x = np.zeros(6, dtype=np.float64)
        self.P = np.eye(6, dtype=np.float64)
        self.H = np.array(
            [
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            ],
            dtype=np.float64,
        )
        self.R = np.eye(3, dtype=np.float64) * self.r_xyz
        self.initialized = False
        self.lost_sec = 0.0
        self.tracked_frames = 0

    def reset(self) -> None:
        self.x.fill(0.0)
        self.P = np.eye(6, dtype=np.float64)
        self.initialized = False
        self.lost_sec = 0.0
        self.tracked_frames = 0

    def init_state(self, pos_world_m: np.ndarray) -> None:
        px, py, pz = [float(v) for v in pos_world_m]
        self.x = np.array([px, 0.0, py, 0.0, pz, 0.0], dtype=np.float64)
        self.P = np.diag([0.02, 2.0, 0.02, 2.0, 0.02, 1.0]).astype(np.float64)
        self.initialized = True
        self.lost_sec = 0.0
        self.tracked_frames = 1

    def predict(self, dt: float) -> np.ndarray:
        if not self.initialized:
            return np.zeros(3, dtype=np.float64)
        dt = float(np.clip(dt, 1e-4, 0.2))
        F = np.array(
            [
                [1.0, dt, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, dt, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, dt],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        q_block = np.array(
            [
                [self.q_pos * dt + 0.333 * self.q_vel * dt**3, 0.5 * self.q_vel * dt**2],
                [0.5 * self.q_vel * dt**2, self.q_vel * dt],
            ],
            dtype=np.float64,
        )
        Q = np.zeros((6, 6), dtype=np.float64)
        Q[0:2, 0:2] = q_block
        Q[2:4, 2:4] = q_block
        Q[4:6, 4:6] = q_block * 0.5

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        return self.position

    def update(self, pos_world_m: Optional[np.ndarray], dt: float) -> bool:
        """执行单拍预测+更新；若 pos_world_m 为 None 则执行丢帧惯性滑行。"""
        if pos_world_m is None:
            if not self.initialized:
                return False
            self.lost_sec += max(0.0, float(dt))
            if self.lost_sec > self.max_lost_sec:
                self.reset()
                return False
            self.predict(dt)
            return True

        z = np.asarray(pos_world_m, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(z)):
            return self.initialized

        if not self.initialized:
            self.init_state(z)
            return True

        self.predict(dt)
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        S_inv = np.linalg.inv(S)
        mahalanobis_d2 = float(y.T @ S_inv @ y)

        if mahalanobis_d2 > self.gate_chi2:
            # 目标跳变过大，重新锚定初始化
            self.init_state(z)
            return True

        K = self.P @ self.H.T @ S_inv
        I6 = np.eye(6, dtype=np.float64)
        I_KH = I6 - K @ self.H
        self.x = self.x + K @ y
        # Joseph 对称正定协方差更新公式，彻底杜绝数值发散产生 NaN
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
        self.lost_sec = 0.0
        self.tracked_frames += 1
        return True

    def predict_position_ahead(self, dt_ahead: float) -> np.ndarray:
        dt_ahead = max(0.0, float(dt_ahead))
        return np.array(
            [
                self.x[0] + self.x[1] * dt_ahead,
                self.x[2] + self.x[3] * dt_ahead,
                self.x[4] + self.x[5] * dt_ahead,
            ],
            dtype=np.float64,
        )

    @property
    def position(self) -> np.ndarray:
        return np.array([self.x[0], self.x[2], self.x[4]], dtype=np.float64)

    @property
    def velocity(self) -> np.ndarray:
        return np.array([self.x[1], self.x[3], self.x[5]], dtype=np.float64)
