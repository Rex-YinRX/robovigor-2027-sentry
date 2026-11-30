# -*- coding: utf-8 -*-
"""启动 2027 RMUL 3V3 哨兵全自主战术行为树节点 (decision_node)。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("sentry_decision"))
    default_cfg = str(share / "config" / "strategy_rmul2027.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument("strategy_yaml", default_value=default_cfg),
            DeclareLaunchArgument("robot_color", default_value="red"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(
                package="sentry_decision",
                executable="decision_node",
                name="decision_node",
                output="screen",
                parameters=[
                    {
                        "strategy_yaml": LaunchConfiguration("strategy_yaml"),
                        "robot_color": LaunchConfiguration("robot_color"),
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
