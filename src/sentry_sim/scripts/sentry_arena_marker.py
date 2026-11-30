#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
模块职责：向 RViz 发布 2027 RMUL 3V3 赛场 DAE 外观网格 Marker（迁移整合自原 sentry_map）
运行平台：PC 仿真端 (sentry_sim)
发布话题：/arena_marker (visualization_msgs/msg/Marker, TRANSIENT_LOCAL)
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker

MESH = Path("worlds/models/rmul_2027/meshes/field.dae")


class ArenaMarker(Node):
    """以 TRANSIENT_LOCAL 发布 2027 赛场网格，供 RViz 显示。"""

    def __init__(self) -> None:
        super().__init__("sentry_arena_marker")
        mesh = Path(get_package_share_directory("sentry_sim")) / MESH
        if not mesh.is_file():
            raise FileNotFoundError(f"场地 DAE 文件不存在：{mesh}")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(Marker, "/arena_marker", qos)
        self.publisher.publish(self._make_marker(mesh.as_uri()))
        self.get_logger().info(f"RMUL 2027 赛场网格已发布：{mesh.as_uri()}")

    def _make_marker(self, uri: str) -> Marker:
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns, marker.id = "rmul_2027", 0
        marker.type, marker.action = Marker.MESH_RESOURCE, Marker.ADD
        marker.mesh_resource = uri
        marker.mesh_use_embedded_materials = True
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 1.0
        marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
        return marker


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArenaMarker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
