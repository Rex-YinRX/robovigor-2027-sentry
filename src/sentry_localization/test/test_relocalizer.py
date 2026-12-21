"""ROS callback tests, using the installed map and a controlled odometry transform."""
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from sentry_localization import relocalizer_node as loc


@pytest.fixture
def node():
    rclpy.init(args=[])
    n = loc.RelocalizerNode()
    tf = TransformStamped()
    tf.header.frame_id = "odom"
    tf.child_frame_id = "base_footprint"
    tf.transform.rotation.w = 1.0
    n.tf_buffer.set_transform_static(tf, "test")
    n.tf_pub = Mock()
    n.status_pub = Mock()
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


def feed(node, xy):
    pts = np.column_stack([xy, np.full(len(xy), 0.2)])
    for _ in range(node.n_frames):
        msg = create_cloud_xyz32(Header(frame_id="base_footprint"), pts.tolist())
        node._on_cloud(msg)


def converge(node):
    scan = (node.tree.data[::50] - node.init_guess[:2, 2]) @ node.init_guess[:2, :2]
    feed(node, scan)
    node._on_timer()
    assert node.status_pub.publish.call_args.args[0].data == "CONVERGED"
    node.tf_pub.sendTransform.assert_called_once()
    return scan


def test_failed_match_suspends_tf_until_recovery(node):
    scan = converge(node)
    bad = np.full((80, 2), 6.0)
    feed(node, bad)
    node._last_check -= Duration(seconds=6)
    feed(node, bad)
    node._on_timer()
    assert node.status_pub.publish.call_args.args[0].data == "FAILED"
    node.tf_pub.sendTransform.assert_called_once()
    feed(node, scan)
    node._last_check -= Duration(seconds=6)
    feed(node, scan)
    node._on_timer()
    assert node.status_pub.publish.call_args.args[0].data == "CONVERGED"
    assert node.tf_pub.sendTransform.call_count == 2


def test_large_correction_rejected_even_with_good_fit(node, monkeypatch):
    scan = converge(node)
    corrected = node.init_guess.copy()
    corrected[0, 2] += node.recheck_jump + 0.01
    monkeypatch.setattr(loc, "_icp_2d", lambda *_: (corrected, 0.01, 0.99))
    node._last_check -= Duration(seconds=6)
    feed(node, scan)
    node._on_timer()
    assert node.status_pub.publish.call_args.args[0].data == "FAILED"
    node.tf_pub.sendTransform.assert_called_once()


def test_missing_cloud_and_clock_reset(node):
    converge(node)
    node._last_check -= Duration(seconds=11)
    node._on_timer()
    assert node.status_pub.publish.call_args.args[0].data == "FAILED"
    node._last_check = node.get_clock().now() + Duration(seconds=1)
    node._on_timer()
    assert node.status_pub.publish.call_args.args[0].data == "INIT"
    assert not node._frames and node._t_map_odom is None
    node.tf_pub.sendTransform.assert_called_once()
