import tempfile
import time
import unittest
from pathlib import Path

from ground_station import GroundStation


class GroundStationTest(unittest.TestCase):
    def setUp(self):
        self.gs = GroundStation()
        self.gs.connect_demo()

    def tearDown(self):
        self.gs.close()

    def test_demo_link_arm_drive_and_emergency_stop(self):
        self.gs.enter_link_and_arm()
        self.gs.set_drive_target(50, 20)
        time.sleep(0.28)
        snap = self.gs.snapshot()
        self.assertTrue(snap["connected"])
        self.assertTrue(snap["uart_drive"])
        self.assertTrue(snap["telemetry"]["armed"])
        self.assertGreater(snap["telemetry"]["speed_l"], 500)

        self.gs.emergency_stop()
        time.sleep(0.15)
        snap2 = self.gs.snapshot()
        self.assertFalse(snap2["uart_drive"])
        self.assertFalse(snap2["telemetry"]["armed"])
        self.assertTrue(snap2["telemetry"]["failsafe"])

    def test_autotune_and_export_go_and_csv(self):
        self.assertTrue(self.gs.start_autotune(simulate=True))
        for _ in range(100):
            if not self.gs.autotune_running and self.gs.autotune_result is not None:
                break
            time.sleep(0.05)
        snap = self.gs.snapshot()
        self.assertFalse(snap["autotune"]["running"])
        self.assertIsNotNone(snap["autotune"]["result"])
        self.assertGreater(len(snap["autotune"]["curve_t"]), 10)

        snippet = self.gs.build_go_config_snippet()
        self.assertIn("Speed: control.SpeedConfig{", snippet)
        self.assertIn("MaxPulsesL:", snippet)

        time.sleep(0.15)
        with tempfile.TemporaryDirectory() as td:
            out_csv = Path(td) / "tel.csv"
            rows = self.gs.export_csv(str(out_csv))
            self.assertGreaterEqual(rows, 1)
            self.assertTrue(out_csv.exists())


if __name__ == "__main__":
    unittest.main()
