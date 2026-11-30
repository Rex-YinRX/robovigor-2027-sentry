# -*- coding: utf-8 -*-
"""
模块职责：启动导航栈 —— 栅格地图 + Keepout 掩码 + Theta* 规划 + MPPI(Omni) 控制 + twist_mux
运行平台：Nano-B / PC Sim (use_sim_time:=true)
订阅：/scan、/perception/obstacle_cloud、TF(map->odom->base_footprint)
发布：/cmd_vel_nav (Nav2) -> twist_mux -> /cmd_vel；/keepout_filter_mask、/costmap_filter_info、/map
Action：/navigate_to_pose（由 sentry_decision 调用）
参数：robot_color:=red|blue 选择对应红/蓝方 Keepout 掩码（封锁对方补给区）。
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    share = Path(get_package_share_directory('sentry_navigation'))
    maps = share / 'maps/rmul_2027'
    color = LaunchConfiguration('robot_color').perform(context).lower()
    keepout_yaml = maps / f'keepout/rmul_2027_keepout_{"blue" if color == "blue" else "red"}.yaml'
    params = str(share / 'config/nav2_omni_mppi.yaml')
    use_sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    common = {'use_sim_time': use_sim}
    remap_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    lifecycle_nodes_a = ['map_server', 'keepout_mask_server', 'costmap_filter_info_server']
    lifecycle_nodes_b = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, common, {'yaml_filename': str(maps / 'occupancy/rmul_2027.yaml')}]),
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server', output='screen',
             parameters=[params, common, {'yaml_filename': str(keepout_yaml)}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='costmap_filter_info_server', output='screen', parameters=[params, common]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_maps',
             output='screen', parameters=[common, {'autostart': True, 'node_names': lifecycle_nodes_a}]),
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params, common], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[params, common]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='screen',
             parameters=[params, common], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[params, common]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_nav',
             output='screen', parameters=[common, {'autostart': True, 'node_names': lifecycle_nodes_b}]),
        Node(package='twist_mux', executable='twist_mux', output='screen',
             parameters=[str(share / 'config/twist_mux.yaml'), common],
             remappings=[('cmd_vel_out', '/cmd_vel')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('robot_color', default_value='red'),
        OpaqueFunction(function=_nodes),
    ])
