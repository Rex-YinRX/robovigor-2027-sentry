# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：离线视频回放源 (video_source.py)
运行平台：队员个人电脑（无工业相机时读取 data/videos/ 下的实录比赛视频调试自瞄）
接口要求：与 GalaxyCameraDriver 保持一致的 start() / stop() / get_frame() 签名。
================================================================================
"""
from pathlib import Path
import time
from typing import Optional, Tuple

import cv2
import numpy as np


class VideoFrameSource:
    """按设定帧率循环读取本地视频文件的图像源。"""

    def __init__(
        self,
        video_path: str = "data/videos/test_armor.mp4",
        fps: float = 90.0,
        loop: bool = True,
    ) -> None:
        self.video_path = video_path
        self.fps = max(1.0, float(fps))
        self.loop = bool(loop)

        self._cap: Optional[cv2.VideoCapture] = None
        self._running = False
        self._last_frame_time = 0.0

    def start(self) -> None:
        path = Path(self.video_path)
        if not path.is_file():
            raise FileNotFoundError(f"未找到测试视频文件: {path}（请将实录视频放入 data/videos/）")
        self._cap = cv2.VideoCapture(str(path))
        if not self._cap.isOpened():
            raise RuntimeError(f"OpenCV 无法打开视频文件: {path}")
        self._last_frame_time = 0.0
        self._running = True

    def stop(self) -> None:
        self._running = False
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def get_frame(self) -> Tuple[Optional[np.ndarray], float]:
        if not self._running or self._cap is None:
            return None, 0.0

        now = time.perf_counter()
        if now - self._last_frame_time < (1.0 / self.fps):
            return None, 0.0
        self._last_frame_time = now

        ok, frame = self._cap.read()
        if not ok or frame is None:
            if self.loop:
                self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, frame = self._cap.read()
            if not ok or frame is None:
                return None, 0.0
        return frame, now
