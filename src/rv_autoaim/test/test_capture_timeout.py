"""Exercise the direct capture loop with a simulated clock and no ROS runtime."""
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]


class CaptureTimeoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        modules = {name: Mock() for name in (
            "rcl_interfaces.msg", "rclpy", "rclpy.callback_groups", "rclpy.executors",
            "rclpy.node", "rclpy.qos", "sensor_msgs.msg", "rv_interfaces.msg",
        )}
        modules["rclpy.node"].Node = object
        # Restore only the ROS stubs. Reloading native modules such as NumPy is unsafe.
        with patch.object(sys, "path", [str(ROOT), *sys.path]):
            for name, stub in modules.items():
                if name in sys.modules:
                    cls.addClassCleanup(sys.modules.__setitem__, name, sys.modules[name])
                else:
                    cls.addClassCleanup(sys.modules.pop, name, None)
                sys.modules[name] = stub
            cls.node_type = runpy.run_path(str(ROOT / "rv_autoaim/autoaim_node.py"))["AutoaimNode"]

    def setUp(self):
        self.node = self.node_type.__new__(self.node_type)
        node = self.node
        node.aim_solver = Mock()
        node.ekf = Mock()
        node.kf_cv = Mock()
        node._last_frame_mono = 10.0
        node._last_frame_stamp = 10.0
        node._camera_driver = Mock()
        node._capture_stop_event = Mock()
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 11000000000
        node._process_frame = Mock()

    def run_frames(self, frames, times):
        node = self.node
        node._capture_stop_event.is_set.side_effect = [False] * len(frames) + [True]
        node._camera_driver.get_frame_with_gap.side_effect = frames
        clock = Mock()
        clock.perf_counter.side_effect = times
        with patch.dict(node._direct_capture_loop.__globals__, time=clock):
            node._direct_capture_loop()

    def test_empty_polls_reset_once_before_recovery(self):
        self.run_frames([(None, 0, 0.01), (None, 0, 0.5), (None, 0, 1.0)], [])
        self.node.aim_solver.reset_fire_readiness.assert_called_once()
        self.node.ekf.reset.assert_called_once()
        self.node.kf_cv.reset.assert_called_once()
        self.assertIsNone(self.node._last_frame_mono)
        self.assertIsNone(self.node._last_frame_stamp)

    def test_gap_without_empty_poll_resets_before_processing(self):
        observed = []
        self.node._process_frame.side_effect = lambda *_: observed.append(
            (self.node.aim_solver.reset_fire_readiness.called, self.node._last_frame_mono)
        )
        self.run_frames([(object(), 11.0, 1.0)], [11.0])
        self.assertEqual(observed, [(True, None)])

    def test_slow_processing_with_continuous_capture(self):
        self.run_frames([(object(), 10.01, 0.01)], [10.5])
        self.node.aim_solver.reset_fire_readiness.assert_not_called()
        self.node.ekf.reset.assert_not_called()

    def test_topic_recovery_resets_before_processing(self):
        msg = Mock(data=bytes(12), width=2, height=2, encoding="bgr8", step=6)
        msg.header.stamp.sec = 11
        msg.header.stamp.nanosec = 0
        self.node._on_image(msg)
        self.node.aim_solver.reset_fire_readiness.assert_called_once()
        self.node.kf_cv.reset.assert_called_once()
        self.node._process_frame.assert_called_once()

    def test_short_empty_poll_preserves_state(self):
        self.run_frames([(None, 0, 0.01), (object(), 10.02, 0.02)], [10.02])
        self.node.aim_solver.reset_fire_readiness.assert_not_called()
        self.node.ekf.reset.assert_not_called()
        self.node.kf_cv.reset.assert_not_called()
        self.node._process_frame.assert_called_once()
