# -*- coding: utf-8 -*-
"""
模块职责：rv_camera 统一帧源接口导出（支持 ROS 2 独立节点发布，也支持与 rv_autoaim 同进程零拷贝调用）
运行平台：Nano-A / PC 离线视频开发端
"""
from rv_camera.galaxy_driver import GalaxyCameraDriver
from rv_camera.video_source import VideoFrameSource

__all__ = ["GalaxyCameraDriver", "VideoFrameSource"]
