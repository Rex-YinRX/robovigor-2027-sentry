# -*- coding: utf-8 -*-
"""插件化装甲板四角点检测子模块。"""
from rv_autoaim.detectors.base_detector import ArmorDetection, BaseArmorDetector
from rv_autoaim.detectors.lightbar_refiner import LightbarRefiner
from rv_autoaim.detectors.yolo_detector import YoloArmorDetector

__all__ = ["ArmorDetection", "BaseArmorDetector", "LightbarRefiner", "YoloArmorDetector"]
