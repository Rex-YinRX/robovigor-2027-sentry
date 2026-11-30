# -*- coding: utf-8 -*-
"""启动 Nano-A 云台串口桥接节点 (gimbal_bridge_node)。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("rv_serial"))
    default_cfg = str(share / "config" / "serial_params.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=default_cfg),
            DeclareLaunchArgument("serial_port", default_value="/dev/rv_gimbal"),
            Node(
                package="rv_serial",
                executable="gimbal_bridge_node",
                name="gimbal_bridge_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"serial_port": LaunchConfiguration("serial_port")},
                ],
            ),
        ]
    )
