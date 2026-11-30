# -*- coding: utf-8 -*-
"""启动双雷达融合节点（+可选 /scan 二维切片）。运行平台：Nano-B / PC Sim。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_perception'))
    use_sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_scan', default_value='true'),
        Node(package='sentry_perception', executable='cloud_fusion_node', name='cloud_fusion_node',
             output='screen',
             parameters=[str(share / 'config/perception_filter.yaml'), {'use_sim_time': use_sim}]),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='pointcloud_to_laserscan', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_scan')),
             parameters=[str(share / 'config/sentry_pointcloud_to_scan.yaml'), {'use_sim_time': use_sim}],
             remappings=[('cloud_in', '/perception/obstacle_cloud'), ('scan', '/scan')]),
    ])
