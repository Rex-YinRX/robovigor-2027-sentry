# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：插件化装甲板检测器抽象基类与统一输出数据结构 (base_detector.py)
运行平台：Nano-A (自瞄板) / PC 离线仿真端
设计目的：
  2027 赛季装甲受击面升级为“主动发光点阵屏幕”（全员 4 块小装甲板）。
  将检测前端抽象为统一 `ArmorDetection` 接口后，无论底层使用：
    - YOLOv8/v11-Pose 四关键点直接回归 (TensorRT .engine / ONNX)，还是
    - 过渡期 2026 矩形框 + LightbarRefiner 传统灯条亚像素四角提取，
  下游的 IPPE PnP、世界系变换、3D EKF 与弹道火控代码无需修改一行！
角点顺序唯一约定 (corners_px, shape=(4,2))：
  0: Top-Left (TL, 左灯条上顶点)
  1: Top-Right (TR, 右灯条上顶点)
  2: Bottom-Right (BR, 右灯条下顶点)
  3: Bottom-Left (BL, 左灯条下顶点)
================================================================================
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import List

import numpy as np


@dataclass
class ArmorDetection:
    """单块被检测到的有效发光小装甲板数据结构。"""

    corners_px: np.ndarray        # shape (4, 2), float64, 顺序严格为 [TL, TR, BR, BL]
    bbox_xyxy: np.ndarray         # shape (4,), float64, [x1, y1, x2, y2]
    color_id: int                 # 1 = 红方灯条(RED), 2 = 蓝方灯条(BLUE)
    robot_id: int                 # 2027 3V3 机器人编号: 1=重装, 3=步兵, 7=哨兵
    confidence: float             # 置信度 [0.0, 1.0]
    is_lit: bool = True           # 是否为主动亮灯存活状态（灭灯尸体必须过滤！）

    @property
    def center_px(self) -> np.ndarray:
        return np.mean(self.corners_px, axis=0)


class BaseArmorDetector(ABC):
    """装甲板四角点检测器统一抽象接口。"""

    @abstractmethod
    def detect(self, bgr_frame: np.ndarray, enemy_color_id: int) -> List[ArmorDetection]:
        """
        输入 BGR8 图像与需要击打的敌方颜色 (1=RED, 2=BLUE)，
        返回过滤掉己方与灭灯尸体后的敌方有效装甲板列表。
        """
        raise NotImplementedError
