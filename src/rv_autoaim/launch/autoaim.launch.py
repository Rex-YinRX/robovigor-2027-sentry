# -*- coding: utf-8 -*-
"""启动 rv_autoaim 传统自瞄核心节点（支持通过 config_file 一键切换哨兵/步兵/重装配置）。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("rv_autoaim"))
    default_cfg = str(share / "config" / "sentry_autoaim.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=default_cfg),
            DeclareLaunchArgument("enable_web", default_value="false"),
            Node(
                package="rv_autoaim",
                executable="autoaim_node",
                name="autoaim_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"web_monitor.enable": LaunchConfiguration("enable_web")},
                ],
            ),
        ]
    )
