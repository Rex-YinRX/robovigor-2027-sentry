# -*- coding: utf-8 -*-
"""
模块职责：发布哨兵整车 TF 树 (robot_state_publisher) + 物理描述 + 可选 RViz 预览
运行平台：Nano-B (真机，rviz:=false) / PC Sim (由 sentry_sim 的 spawn launch 以 robot_description 参数复用)
订阅：/joint_states（真机来自 rv_serial/chassis_bridge_node 的大 Yaw 编码器；仿真来自 Gazebo 插件）
发布：/robot_description、/tf、/tf_static、/sentry_description/robot_description_physics
TF 树：base_footprint -> base_link -> chassis_link -> gimbal_yaw_link
         -> [small_yaw_link -> front_camera_link -> front_camera_optical_frame,
             mid360s_link, odin1_lite_mount_link -> odin1_lite_link]
扩展接口：新增传感器只需在 config/frames.yaml 加外参并在 urdf/sensors.xacro 加一个 lidar_mount。
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

from sentry_description.sentry_display_description import display_description


def enabled(context, name):
    """按字符串解析 launch 开关，避免非空 'false' 被当真值。"""
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def publish(context):
    physics = LaunchConfiguration('robot_description').perform(context)
    if not physics:
        physics = xacro.process_file(LaunchConfiguration('model').perform(context)).toxml()
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    preview_joints = enabled(context, 'preview_joints')
    display = display_description(physics, show_small_yaw_marker=False)
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(display, value_type=str),
                          'use_sim_time': sim_time}],
             output='screen'),
        Node(package='sentry_description', executable='sentry_description_publisher',
             parameters=[{'robot_description': ParameterValue(physics, value_type=str)}],
             output='screen'),
    ]
    if preview_joints:
        nodes.append(Node(package='joint_state_publisher', executable='joint_state_publisher',
                          parameters=[{'use_sim_time': sim_time}], output='screen'))
    if enabled(context, 'rviz'):
        nodes.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            parameters=[{'use_sim_time': sim_time}],
            arguments=['-d', LaunchConfiguration('rviz_config').perform(context)]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_description'))
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=str(share / 'urdf/sentry.urdf.xacro')),
        DeclareLaunchArgument('robot_description', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='打开 RViz 预览（真机 Nano-B 禁用，PC 调试用）'),
        DeclareLaunchArgument('preview_joints', default_value='false',
                              description='无下位机时用 joint_state_publisher 发布零位关节'),
        DeclareLaunchArgument('rviz_config', default_value=str(share / 'rviz/sentry_description.rviz')),
        OpaqueFunction(function=publish),
    ])
