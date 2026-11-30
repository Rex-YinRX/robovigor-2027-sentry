#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
模块职责：双雷达点云投影、车身自滤除与融合节点 (cloud_fusion_node.py)
运行平台：Nano-B (192.168.10.2) / PC Gazebo 仿真
订阅话题：
  - /mid360s/points             (PointCloud2, mid360s_link)    : 360° 全向点云
  - /manifold/device0/cloud/raw (PointCloud2, odin1_lite_link) : 120° 前向稠密点云
  - TF (base_footprint <- 雷达坐标系，含大 Yaw 实时旋转角)
发布话题：
  - /perception/obstacle_cloud  (PointCloud2, base_footprint)  : 水平底盘系障碍点云

【代码要求与队员改进思考方向】
  两颗雷达均装在大 Yaw 转台上随云台旋转，必须先经实时 TF 投影回不随大 Yaw 转动的水平底盘系
  `base_footprint`，再用 CropBox 挖掉本车半径内的机身/枪管，最后截取高度带喂给 Nav2。
  现有基线代码的局限（请导航感知组思考优化）：
    1. 大 Yaw 高速转动时，若点云时间戳与编码器 `/joint_states` 存在毫秒级偏差，投影后的墙壁会出现旋转拖影；
    2. 全向轮急加减速车身俯仰微倾时，固定高度阈值 (0.08m) 可能误把远处地面当成障碍物；
    3. Python 处理高密度双雷达点云 CPU 占用偏高，后期可评估是否改用 C++ PCL 节点实现。
================================================================================
"""
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def _quat_trans_to_mat(qx: float, qy: float, qz: float, qw: float, tx: float, ty: float, tz: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(4)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    mat[:3, 3] = [tx, ty, tz]
    return mat


class CloudFusionNode(Node):
    """将随大 Yaw 旋转的双雷达点云统一变换至 base_footprint 并滤除自身车体。"""

    def __init__(self) -> None:
        super().__init__("cloud_fusion_node")
        self.declare_parameter("target_frame", "base_footprint")
        self.declare_parameter("mid360_topic", "/mid360s/points")
        self.declare_parameter("odin_topic", "/manifold/device0/cloud/raw")
        self.declare_parameter("output_topic", "/perception/obstacle_cloud")
        self.declare_parameter("enable_odin", True)
        self.declare_parameter("publish_hz", 15.0)
        self.declare_parameter("max_cloud_age_sec", 0.30)
        self.declare_parameter("voxel_size", 0.04)
        self.declare_parameter("range_min", 0.15)
        self.declare_parameter("range_max", 12.0)
        self.declare_parameter("body_half_x", 0.30)
        self.declare_parameter("body_half_y", 0.30)
        self.declare_parameter("body_z_min", -0.05)
        self.declare_parameter("body_z_max", 0.80)
        self.declare_parameter("obstacle_z_min", 0.08)
        self.declare_parameter("obstacle_z_max", 0.65)

        self.target_frame = str(self.get_parameter("target_frame").value)
        self.voxel = float(self.get_parameter("voxel_size").value)
        self.max_age = float(self.get_parameter("max_cloud_age_sec").value)
        self.r_min = float(self.get_parameter("range_min").value)
        self.r_max = float(self.get_parameter("range_max").value)
        self.bx = float(self.get_parameter("body_half_x").value)
        self.by = float(self.get_parameter("body_half_y").value)
        self.bz_min = float(self.get_parameter("body_z_min").value)
        self.bz_max = float(self.get_parameter("body_z_max").value)
        self.oz_min = float(self.get_parameter("obstacle_z_min").value)
        self.oz_max = float(self.get_parameter("obstacle_z_max").value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)

        self._latest = {"mid360": None, "odin": None}
        self.create_subscription(
            PointCloud2, str(self.get_parameter("mid360_topic").value), lambda m: self._store("mid360", m), qos
        )
        if bool(self.get_parameter("enable_odin").value):
            self.create_subscription(
                PointCloud2, str(self.get_parameter("odin_topic").value), lambda m: self._store("odin", m), qos
            )

        self.pub = self.create_publisher(PointCloud2, str(self.get_parameter("output_topic").value), 5)
        self.create_timer(1.0 / float(self.get_parameter("publish_hz").value), self._on_timer)
        self.get_logger().info("CloudFusionNode started.")

    def _store(self, key: str, msg: PointCloud2) -> None:
        self._latest[key] = (msg, self.get_clock().now())

    def _filter_cloud(self, pts_lidar: np.ndarray, tf_mat: np.ndarray) -> np.ndarray:
        pts = pts_lidar[np.all(np.isfinite(pts_lidar), axis=1)]
        if len(pts) == 0:
            return np.zeros((0, 3), dtype=np.float32)

        pts_base = pts @ tf_mat[:3, :3].T + tf_mat[:3, 3]
        dist = np.hypot(pts_base[:, 0], pts_base[:, 1])
        in_body = (
            (np.abs(pts_base[:, 0]) <= self.bx)
            & (np.abs(pts_base[:, 1]) <= self.by)
            & (pts_base[:, 2] >= self.bz_min)
            & (pts_base[:, 2] <= self.bz_max)
        )
        keep = (
            (dist >= self.r_min)
            & (dist <= self.r_max)
            & (~in_body)
            & (pts_base[:, 2] >= self.oz_min)
            & (pts_base[:, 2] <= self.oz_max)
        )
        return pts_base[keep].astype(np.float32)

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        clouds = []

        for key in ("mid360", "odin"):
            entry = self._latest[key]
            if entry is None:
                continue
            msg, recv_time = entry
            if (now - recv_time).nanoseconds * 1e-9 > self.max_age:
                continue
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame, msg.header.frame_id, rclpy.time.Time(), timeout=Duration(seconds=0.02)
                )
            except TransformException as exc:
                self.get_logger().warn(f"TF {self.target_frame}<-{msg.header.frame_id} missing: {exc}", throttle_duration_sec=2.0)
                continue

            q, t = tf.transform.rotation, tf.transform.translation
            tf_mat = _quat_trans_to_mat(q.x, q.y, q.z, q.w, t.x, t.y, t.z)

            raw_pts = (
                point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
                if hasattr(point_cloud2, "read_points_numpy")
                else np.array(
                    [[p[0], p[1], p[2]] for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)],
                    dtype=np.float32,
                )
            )
            clouds.append(self._filter_cloud(np.asarray(raw_pts, dtype=np.float64).reshape(-1, 3), tf_mat))

        if clouds and any(len(c) > 0 for c in clouds):
            merged = np.vstack([c for c in clouds if len(c) > 0])
            if self.voxel > 0.0 and len(merged) > 0:
                keys = np.floor(merged / self.voxel).astype(np.int64)
                _, idx = np.unique(keys, axis=0, return_index=True)
                merged = merged[np.sort(idx)]
        else:
            merged = np.zeros((0, 3), dtype=np.float32)

        hdr = Header()
        hdr.stamp = now.to_msg()
        hdr.frame_id = self.target_frame
        self.pub.publish(point_cloud2.create_cloud_xyz32(hdr, merged.tolist()))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CloudFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
