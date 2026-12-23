"""Offline hot-plug tests using the real capture thread and a fake gxipy."""
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rv_camera.galaxy_driver import GalaxyCameraDriver  # noqa: E402


def camera(value):
    cam = Mock()
    cam.BalanceRatioSelector.is_implemented.return_value = False
    cam.PixelColorFilter.is_implemented.return_value = False
    cam.PixelFormat.get.return_value = (0, "BayerRG8")
    raw = Mock()
    raw.get_status.return_value = 0
    raw.get_numpy_array.return_value = np.full((8, 8), value, np.uint8)

    def read(timeout):
        time.sleep(0.002)
        return raw

    cam.data_stream = [Mock(get_image=Mock(side_effect=read))]
    return cam


class ReconnectTests(unittest.TestCase):
    def setUp(self):
        sdk = Mock()
        sdk.GxFrameStatusList.SUCCESS = 0
        self.manager = sdk.DeviceManager.return_value
        self.devices = {}
        self.manager.update_device_list.side_effect = lambda: (
            len(self.devices), [{"sn": sn} for sn in self.devices]
        )
        self.manager.open_device_by_sn.side_effect = self.devices.__getitem__
        mock_sdk = patch.dict(sys.modules, gxipy=sdk)
        mock_sdk.start()
        self.addCleanup(mock_sdk.stop)
        self.driver = GalaxyCameraDriver(rotate_180=True)
        self.driver._FRAME_TIMEOUT = 0.07
        self.driver._RETRY_DELAY = 0.01
        self.addCleanup(self.driver.stop)

    def wait_for(self, predicate):
        end = time.monotonic() + 2
        while time.monotonic() < end:
            if predicate():
                return
            time.sleep(0.003)
        self.fail("timed out waiting for " + str(predicate))

    def test_unplugged_start_and_interruptible_stop(self):
        self.driver._RETRY_DELAY = 5
        self.driver.start()
        self.wait_for(lambda: self.manager.update_device_list.called)
        self.driver.stop()
        self.assertFalse(self.driver._thread.is_alive())
        self.assertEqual(self.driver.get_frame(), (None, 0.0))

    def test_late_attach_and_failed_initialization(self):
        self.driver.start()
        self.wait_for(lambda: self.manager.update_device_list.called)
        bad = camera(1)
        bad.stream_on.side_effect = RuntimeError("busy")
        bad.stream_off.side_effect = RuntimeError("not streaming")
        self.devices["A"] = bad
        self.wait_for(lambda: bad.close_device.called)
        self.devices["B"] = camera(2)
        del self.devices["A"]
        self.wait_for(lambda: self.driver.get_frame()[0] is not None)
        self.assertEqual(self.driver.serial_number, "B")

    def test_disconnect_drops_frame_and_pins_serial(self):
        first = self.devices["A"] = camera(1)
        self.driver.start()
        self.wait_for(lambda: self.driver.frames_skipped > 0)
        self.devices["B"] = camera(2)
        del self.devices["A"]
        first.data_stream[0].get_image.side_effect = OSError("unplugged")
        self.wait_for(lambda: first.close_device.called)
        self.assertEqual(self.driver.get_frame(), (None, 0.0))
        self.wait_for(lambda: self.manager.update_device_list.call_count >= 2)
        self.devices["B"].stream_on.assert_not_called()
        second = self.devices["A"] = camera(3)
        self.wait_for(lambda: self.driver.reconnect_count == 1)
        frame, stamp = self.driver.get_frame()
        self.assertTrue((frame == 3).all())
        self.assertGreater(stamp, 0)
        second.ExposureTime.set.assert_called_once_with(self.driver.exposure_us)
        second.Gain.set.assert_called_once_with(self.driver.gain_db)
        self.driver.stop()
        second.close_device.assert_called_once()
        self.assertEqual(self.driver.get_frame(), (None, 0.0))

    def test_transient_errors_do_not_reopen(self):
        cam = self.devices["A"] = camera(4)
        read = cam.data_stream[0].get_image
        good = read.side_effect
        errors = iter([None, RuntimeError("temporary")])

        def intermittent(timeout):
            item = next(errors, good)
            if isinstance(item, Exception):
                raise item
            return good(timeout) if item is good else None

        read.side_effect = intermittent
        self.driver.start()
        self.wait_for(lambda: self.driver.get_frame()[0] is not None)
        self.assertEqual(self.manager.open_device_by_sn.call_count, 1)

    def test_persistent_timeout_or_conversion_error(self):
        bad_raw = Mock()
        bad_raw.get_status.return_value = 0
        bad_raw.get_numpy_array.side_effect = RuntimeError("conversion failed")
        for result in (None, bad_raw):
            with self.subTest(result=result):
                cam = self.devices["A"] = camera(5)
                cam.data_stream[0].get_image.side_effect = lambda timeout: result
                self.driver.start()
                self.wait_for(lambda: cam.close_device.called)
                self.devices["A"] = camera(6)
                self.wait_for(lambda: self.driver.get_frame()[0] is not None)
                self.driver.stop()

    def test_slow_consumer_and_repeated_start(self):
        cam = self.devices["A"] = camera(7)
        self.driver.start()
        worker = self.driver._thread
        self.driver.start()
        self.assertIs(worker, self.driver._thread)
        self.wait_for(lambda: self.driver.frames_skipped > 0)
        time.sleep(2 * self.driver._FRAME_TIMEOUT)
        self.assertEqual(self.driver.state, "streaming")
        cam.close_device.assert_not_called()
        self.driver.stop()
        self.driver.stop()
        cam.close_device.assert_called_once()
        self.assertEqual(self.driver.state, "stopped")

    def test_twenty_reconnects(self):
        self.driver._FRAME_TIMEOUT = 0.025
        self.devices["A"] = camera(0)
        self.driver.start()
        self.wait_for(lambda: self.driver.state == "streaming")
        for cycle in range(1, 21):
            old = self.devices["A"]
            self.devices["A"] = camera(cycle)
            old.data_stream[0].get_image.side_effect = OSError("unplugged")
            self.wait_for(lambda: self.driver.reconnect_count == cycle)
            old.close_device.assert_called_once()
            frame, _ = self.driver.get_frame()
            self.assertTrue((frame == cycle).all())
        self.assertEqual(self.manager.open_device_by_sn.call_count, 21)
