# -*- coding: utf-8 -*-
"""
模块职责：启动 Odin1 Lite 厂家 v3.x 驱动（迁移自 robovigor sentry_sensors，保留用于单独调试 Odin）
运行平台：Nano-B；需先安装并 source 官方 odin_ros_driver_rev1。
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start_driver(context):
    try:
        share = Path(get_package_share_directory('odin_ros_driver_rev1'))
    except LookupError as error:
        raise RuntimeError('请先安装/source 官方 Odin1 Lite 驱动，见 third_party/odin_sdk/README.md') from error
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/odin1Lite.launch.py')),
        launch_arguments={key: LaunchConfiguration(key) for key in (
            'start_rviz', 'topic_prefix', 'raw_frame_id', 'tf_publish_rate')}.items())]


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_perception'))
    return LaunchDescription([
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument('topic_prefix', default_value='manifold'),
        DeclareLaunchArgument('device_index', default_value='0'),
        DeclareLaunchArgument('raw_frame_id', default_value='odin1_lite_link'),
        DeclareLaunchArgument('tf_publish_rate', default_value='50'),
        DeclareLaunchArgument('perception', default_value='false',
                              description='启用 /scan 二维切片（需 TF 有效）'),
        DeclareLaunchArgument('target_frame', default_value='base_footprint'),
        DeclareLaunchArgument('cloud_topic', default_value=[
            '/', LaunchConfiguration('topic_prefix'), '/device',
            LaunchConfiguration('device_index'), '/cloud/raw']),
        OpaqueFunction(function=start_driver),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/sentry_pointcloud_to_scan.launch.py')),
            launch_arguments={'use_sim_time': 'false',
                              'cloud_topic': LaunchConfiguration('cloud_topic'),
                              'target_frame': LaunchConfiguration('target_frame')}.items(),
            condition=IfCondition(LaunchConfiguration('perception'))),
    ])
