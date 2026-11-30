# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：ROI 内两侧灯条角点提取与灭灯尸体过滤基线 (lightbar_refiner.py)
运行平台：Nano-A / PC 调试端
【代码要求与目的】
  1. 将水平检测框精细化为有序四角点 [TL, TR, BR, BL]，供下游四点 PnP 解算；
  2. 过滤已战亡断电（灯条熄灭）的机器人，防止浪费哨兵固定的 750 发弹药。
【现有问题与思考提示】
  当前仅使用了固定灰度/通道差阈值和最小外接矩形提取灯条，在赛场强反光地板、
  2027 高亮点阵屏边缘溢光或高速运动拖影下，左右灯条可能粘连或误检。
  请视觉组思考更稳定的灯条主轴提取、配对几何约束与灭灯判定准则。
================================================================================
"""
import math
from typing import List, Optional, Tuple

import cv2
import numpy as np


class LightbarRefiner:
    """在检测框 ROI 内提取两侧物理灯条上下顶点。"""

    def __init__(self, min_brightness: int = 110, color_diff_thresh: int = 35) -> None:
        self.min_brightness = int(min_brightness)
        self.color_diff_thresh = int(color_diff_thresh)

    def refine_roi_corners(
        self, bgr_frame: np.ndarray, bbox_xyxy: np.ndarray, enemy_color_id: int
    ) -> Tuple[Optional[np.ndarray], bool]:
        """
        输入 BGR 原图、单目标包围盒 [x1,y1,x2,y2] 与敌方颜色 (1=RED, 2=BLUE)，
        返回 (corners_4x2 [TL, TR, BR, BL] 或 None, is_lit 是否亮灯存活)。
        """
        h_img, w_img = bgr_frame.shape[:2]
        x1, y1, x2, y2 = [float(v) for v in bbox_xyxy]
        pad_x = max(4.0, (x2 - x1) * 0.12)
        pad_y = max(4.0, (y2 - y1) * 0.20)

        rx1 = max(0, int(math.floor(x1 - pad_x)))
        ry1 = max(0, int(math.floor(y1 - pad_y)))
        rx2 = min(w_img, int(math.ceil(x2 + pad_x)))
        ry2 = min(h_img, int(math.ceil(y2 + pad_y)))
        if rx2 - rx1 < 8 or ry2 - ry1 < 8:
            return None, False

        roi = bgr_frame[ry1:ry2, rx1:rx2]
        b_ch, _, r_ch = cv2.split(roi)
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        if int(gray.max()) < self.min_brightness:
            return None, False

        diff = cv2.subtract(r_ch, b_ch) if enemy_color_id == 1 else cv2.subtract(b_ch, r_ch)
        _, bright_mask = cv2.threshold(gray, self.min_brightness, 255, cv2.THRESH_BINARY)
        _, color_mask = cv2.threshold(diff, self.color_diff_thresh, 255, cv2.THRESH_BINARY)
        mask = cv2.bitwise_and(bright_mask, color_mask)

        bars = self._find_candidate_bars(mask, offset_xy=(rx1, ry1))
        if len(bars) < 2:
            shrink_y = (y2 - y1) * 0.12
            fallback = np.array(
                [[x1, y1 + shrink_y], [x2, y1 + shrink_y], [x2, y2 - shrink_y], [x1, y2 - shrink_y]],
                dtype=np.float64,
            )
            return fallback, True

        bars.sort(key=lambda item: item["length"], reverse=True)
        left_bar, right_bar = sorted(bars[:2], key=lambda item: item["center"][0])
        corners = np.array(
            [left_bar["top"], right_bar["top"], right_bar["bottom"], left_bar["bottom"]],
            dtype=np.float64,
        )
        return corners, True

    @staticmethod
    def _find_candidate_bars(mask: np.ndarray, offset_xy: Tuple[int, int]) -> List[dict]:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        ox, oy = offset_xy
        bars: List[dict] = []
        for cnt in contours:
            if len(cnt) < 5 or cv2.contourArea(cnt) < 10.0:
                continue
            (cx, cy), (rw, rh), _ = cv2.minAreaRect(cnt)
            length = max(rw, rh)
            width = max(min(rw, rh), 1e-3)
            if length / width < 1.3:
                continue

            vx_arr, vy_arr, _, _ = cv2.fitLine(cnt, cv2.DIST_L2, 0, 0.01, 0.01)
            vx, vy = float(vx_arr[0]), float(vy_arr[0])
            if vy < 0.0:
                vx, vy = -vx, -vy
            if abs(math.degrees(math.atan2(vx, vy))) > 38.0:
                continue

            half_l = 0.5 * length
            bars.append(
                {
                    "center": (cx + ox, cy + oy),
                    "length": float(length),
                    "top": (cx + ox - vx * half_l, cy + oy - vy * half_l),
                    "bottom": (cx + ox + vx * half_l, cy + oy + vy * half_l),
                }
            )
        return bars
