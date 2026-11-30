# -*- coding: utf-8 -*-
"""
模块职责：一键启动 Mid-360S (360° 全局视野) 与 Odin1 Lite (120° 前向稠密视野) 双雷达驱动
运行平台：Nano-B (192.168.10.2)
发布话题：
  /mid360s/points (PointCloud2, frame mid360s_link)、/livox/imu；
  /manifold/device0/cloud/raw (PointCloud2, frame odin1_lite_link，由厂家 odin_ros_driver_rev1 发布)
TF：雷达坐标系由 sentry_description 的 robot_state_publisher 发布，本包不发 TF。
降级策略：enable_odin:=false 仅运行 Mid-360S；厂家 Odin 驱动未安装时自动跳过并告警，不阻塞导航联调。
扩展接口：livox_ros_driver2 的 xfer_format 切换为 1 (CustomMsg) 后供 Point-LIO 使用。
"""
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _enabled(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def _start(context):
    share = Path(get_package_share_directory('sentry_sensors'))
    actions = []
    if _enabled(context, 'enable_mid360'):
        actions.append(Node(
            package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_lidar_publisher', output='screen',
            parameters=[{
                'xfer_format': int(LaunchConfiguration('livox_xfer_format').perform(context)),
                'multi_topic': 0, 'data_src': 0, 'publish_freq': 10.0,
                'output_data_type': 0, 'frame_id': 'mid360s_link',
                'user_config_path': str(share / 'config/mid360s_config.json'),
                'cmdline_input_bd_code': 'livox0000000001',
            }],
            remappings=[('livox/lidar', '/mid360s/points')]))
    if _enabled(context, 'enable_odin'):
        try:
            odin = Path(get_package_share_directory('odin_ros_driver_rev1'))
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(odin / 'launch/odin1Lite.launch.py')),
                launch_arguments={
                    'start_rviz': 'false',
                    'topic_prefix': LaunchConfiguration('topic_prefix').perform(context),
                    'raw_frame_id': 'odin1_lite_link',
                    'tf_publish_rate': '50'}.items()))
        except PackageNotFoundError:
            actions.append(LogInfo(msg='[sentry_sensors] odin_ros_driver_rev1 未安装，跳过 Odin1 Lite（见 third_party/odin_sdk/README.md）'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enable_mid360', default_value='true'),
        DeclareLaunchArgument('enable_odin', default_value='true'),
        DeclareLaunchArgument('topic_prefix', default_value='manifold'),
        DeclareLaunchArgument('livox_xfer_format', default_value='0',
                              description='0=PointCloud2, 1=livox CustomMsg(Point-LIO)'),
        OpaqueFunction(function=_start),
    ])
