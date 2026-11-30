# -*- coding: utf-8 -*-
"""
模块职责：Nav2 目标点发送工具（命令行调试 / 决策包外的独立自测）
运行平台：Nano-B / PC Sim
用法：ros2 run sentry_navigation send_goal 6.0 4.0   # 前往中央控制区中心 (6.0, 4.0)
调用 Action：/navigate_to_pose (nav2_msgs/action/NavigateToPose)；frame_id=map。
"""
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


def main(args=None) -> int:
    rclpy.init(args=args)
    argv = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    if len(argv) < 2:
        print('usage: send_goal X Y [YAW]')
        rclpy.shutdown()
        return 1
    node = Node('send_goal')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    if not client.wait_for_server(timeout_sec=5.0):
        node.get_logger().error('navigate_to_pose server unavailable')
        rclpy.shutdown()
        return 1
    import math
    goal = NavigateToPose.Goal()
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x, pose.pose.position.y = float(argv[0]), float(argv[1])
    yaw = float(argv[2]) if len(argv) > 2 else 0.0
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    goal.pose = pose
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    node.get_logger().info('goal sent')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
