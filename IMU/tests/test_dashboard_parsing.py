"""Pure telemetry parsing checks; no serial port or BLE adapter required."""

import queue
import struct
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import imu_dashboard
from imu_dashboard import (
    ImuDashboard, LedSimulator, parse_ble_sample, parse_hall_line, parse_hall_sample, parse_sample,
)


class DashboardParsingTests(unittest.TestCase):
    def test_ble_frame_matches_firmware_layout(self):
        frame = struct.pack("<10h", 16384, 0, -16384, 131, 0, -131, 2550, 1234, -567, 18000)
        sample = parse_ble_sample(frame)
        self.assertIsNotNone(sample)
        self.assertEqual(sample["acc_raw"], (16384, 0, -16384))
        self.assertEqual(sample["acc"], (1.0, 0.0, -1.0))
        self.assertEqual(sample["gyro"], (1.0, 0.0, -1.0))
        self.assertEqual(sample["temp_c"], 25.5)
        self.assertEqual(sample["angles"], (12.34, -5.67, 180.0))
        self.assertIsNone(sample["temp_raw"])
        self.assertIsNone(sample["int_status"])

    def test_ble_rejects_incomplete_frame(self):
        self.assertIsNone(parse_ble_sample(bytes(19)))
        self.assertIsNone(parse_ble_sample(bytes(21)))

    def test_serial_parser_still_includes_extra_fields(self):
        line = (
            "RAW A[16384,0,-16384] T[340] G[131,0,-131] | "
            "ACC[g]=1.000,0.000,-1.000 GYRO[dps]=1.00,0.00,-1.00 "
            "TEMP[C]=37.53 ANGLE[deg]=10.00,20.00,30.00 INT=0x01"
        )
        sample = parse_sample(line)
        self.assertIsNotNone(sample)
        self.assertEqual(sample["temp_raw"], 340)
        self.assertEqual(sample["int_status"], 1)
        self.assertEqual(sample["acc"], (1.0, 0.0, -1.0))

    def test_hall_frames_and_serial_heartbeat(self):
        self.assertEqual(parse_hall_sample(struct.pack("<IB", 42, 0)), (42, 0))
        self.assertEqual(parse_hall_sample(struct.pack("<IB", 0xFFFFFFFF, 1)), (0xFFFFFFFF, 1))
        self.assertIsNone(parse_hall_sample(bytes(4)))
        self.assertIsNone(parse_hall_sample(struct.pack("<IB", 42, 2)))
        self.assertEqual(parse_hall_line("HALL COUNT=42 LEVEL=0\n"), (42, 0))
        self.assertEqual(parse_hall_line("log: HALL COUNT=0 LEVEL=1"), (0, 1))
        self.assertIsNone(parse_hall_line("HALL COUNT=42 LEVEL=3"))

    def test_hall_ignores_stale_initial_read_after_notification(self):
        class Var:
            value = None

            def set(self, value):
                self.value = value

        receiver = SimpleNamespace(hall_last_count=None, hall_count_var=Var(), hall_level_var=Var())
        ImuDashboard._update_hall(receiver, (7, 0))
        ImuDashboard._update_hall(receiver, (6, 1), initial=True)
        self.assertEqual(receiver.hall_count_var.value, "7 次")
        self.assertEqual(receiver.hall_level_var.value, "低电平 · 触发")
        ImuDashboard._update_hall(receiver, (0, 1))  # A later board reset is not stale.
        self.assertEqual(receiver.hall_count_var.value, "0 次")

    def test_led_requires_three_consecutive_strictly_over_threshold_samples(self):
        led = LedSimulator()
        for _ in range(3):
            self.assertIsNone(led.step((1.0, -1.0, 0.0)))
        self.assertFalse(led.active)
        self.assertIsNone(led.step((1.1, 0.0, 0.0)))
        self.assertIsNone(led.step((0.0, 0.0, 0.0)))  # A brief spike resets the count.
        self.assertIsNone(led.step((0.0, -1.1, 0.0)))
        self.assertIsNone(led.step((0.0, -1.1, 0.0)))
        self.assertEqual(led.step((0.0, -1.1, 0.0)), "红")
        self.assertTrue(led.active)

    def test_led_strobes_red_green_blue_purple_with_off_phases(self):
        led = LedSimulator()
        colors = [led.step((0.0, 0.0, 1.1)) for _ in range(11)]
        self.assertEqual(
            colors,
            [None, None, "红", None, "绿", None, "蓝", None, "紫", None, "红"],
        )

    def test_led_stops_after_three_below_threshold_samples(self):
        led = LedSimulator()
        for _ in range(3):
            led.step((1.1, 0.0, 0.0))
        self.assertIsNone(led.step((0.0, 0.0, 0.0)))
        self.assertTrue(led.active)
        self.assertEqual(led.step((0.0, 0.0, 0.0)), "绿")
        self.assertTrue(led.active)
        self.assertIsNone(led.step((0.0, 0.0, 0.0)))
        self.assertFalse(led.active)
        self.assertEqual(led.strobe_step, 0)

    def test_scan_matches_advertised_name_even_without_cached_device_name(self):
        class FakeScanner:
            @staticmethod
            async def discover(*, timeout, return_adv):
                self.assertTrue(return_adv)
                return {
                    "one": (
                        SimpleNamespace(name=None, address="AA:BB"),
                        SimpleNamespace(local_name="C3-BLE-IMU"),
                    ),
                    "other": (
                        SimpleNamespace(name="unrelated", address="CC:DD"),
                        SimpleNamespace(local_name=None),
                    ),
                }

        receiver = SimpleNamespace(events=queue.Queue())
        with patch.object(imu_dashboard, "BleakScanner", FakeScanner):
            ImuDashboard._scan_ble(receiver, 3)
        generation, kind, devices = receiver.events.get_nowait()
        self.assertEqual((generation, kind), (3, "devices"))
        self.assertEqual(list(devices), ["C3-BLE-IMU · AA:BB"])

    def test_ble_notification_reaches_dashboard_event_queue(self):
        frame = struct.pack("<10h", 16384, 0, 0, 0, 0, 0, 2300, 100, 200, 300)
        hall_frame = struct.pack("<IB", 7, 0)
        test_case = self

        class FakeClient:
            def __init__(self, device, timeout):
                self.is_connected = True
                self.device = device

            async def __aenter__(self):
                return self

            async def __aexit__(self, *_exc):
                return None

            async def start_notify(self, uuid, callback):
                test_case.assertIn(uuid, (imu_dashboard.BLE_IMU_UUID, imu_dashboard.BLE_HALL_UUID))
                callback(None, frame if uuid == imu_dashboard.BLE_IMU_UUID else hall_frame)
                if uuid == imu_dashboard.BLE_HALL_UUID:
                    self.is_connected = False

            async def read_gatt_char(self, uuid):
                test_case.assertEqual(uuid, imu_dashboard.BLE_HALL_UUID)
                return hall_frame

        receiver = SimpleNamespace(events=queue.Queue())
        device = SimpleNamespace(address="AA:BB")
        with patch.object(imu_dashboard, "BleakClient", FakeClient):
            ImuDashboard._ble_reader(receiver, device, threading.Event(), 7)
        events = list(receiver.events.queue)
        self.assertEqual([(gen, kind) for gen, kind, _ in events], [
            (7, "sample"), (7, "hall"), (7, "hall_initial"), (7, "connected"), (7, "disconnected"),
        ])
        self.assertEqual(events[0][2]["temp_c"], 23.0)
        self.assertEqual(events[1][2], (7, 0))


if __name__ == "__main__":
    unittest.main()
