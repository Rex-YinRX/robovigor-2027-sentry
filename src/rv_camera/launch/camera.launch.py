# -*- coding: utf-8 -*-
"""启动 rv_camera 图像采集节点（支持实车 galaxy / 离线 video / 纯软件 synthetic）。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("rv_camera"))
    default_cfg = str(share / "config" / "sentry_camera.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=default_cfg),
            DeclareLaunchArgument("source_type", default_value="galaxy"),
            Node(
                package="rv_camera",
                executable="camera_node",
                name="camera_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"source_type": LaunchConfiguration("source_type")},
                ],
            ),
        ]
    )
