"""host/desktop/test_session_autotune.py — CarSession、SimCar（Slew/AK/TurnAngle/DriveDist）与共享连接 Auto-Tune 单测。"""
from __future__ import annotations

import tempfile
import threading
import time
import unittest
from pathlib import Path
import sys

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import autotune
import protocol as proto
from session import CarSession
from sim_car import GIMBAL_PITCH_CENTER_AKEMAN, GIMBAL_PITCH_CENTER_ARCADE, SimCar


class SimCarAndSessionTest(unittest.TestCase):
    def test_akeman_pitch_75_and_arcade_80(self):
        sess = CarSession()
        try:
            sess.connect("demo://akeman")
            time.sleep(0.15)
            snap = sess.snapshot()
            self.assertEqual(snap["telemetry"]["gimbal_pitch_deg"], GIMBAL_PITCH_CENTER_AKEMAN)
            self.assertEqual(snap["telemetry"]["gimbal_pitch_deg"], 75)
            self.assertEqual(sess.default_gimbal_center(), (75, 90))
        finally:
            sess.close()

        sess2 = CarSession()
        try:
            sess2.connect("demo://arcade")
            time.sleep(0.15)
            snap2 = sess2.snapshot()
            self.assertEqual(snap2["telemetry"]["gimbal_pitch_deg"], GIMBAL_PITCH_CENTER_ARCADE)
            self.assertEqual(snap2["telemetry"]["gimbal_pitch_deg"], 80)
            self.assertEqual(sess2.default_gimbal_center(), (80, 90))
        finally:
            sess2.close()

    def test_stop_gen_prevents_stale_drive_revival_and_cmd_reject_alert(self):
        sess = CarSession()
        try:
            sess.connect("demo://arcade")
            time.sleep(0.1)
            # Arcade 不支持 ch0 转向，下发应记录 cmd reject 告警
            sess.set_steering_angle(100)
            time.sleep(0.05)
            rej = sess.snapshot()["last_cmd_reject"]
            self.assertIsNotNone(rej)
            self.assertEqual(rej["result"], proto.RESULT_UNSUPPORTED)

            self.assertTrue(sess.enter_link_and_arm())
            old_gen = sess.snapshot()["stop_gen"]
            sess.emergency_stop()
            # 过期 stop_gen 写入被拦截，绝不复活驱动
            sess.set_drive_target(40, 0, stop_gen=old_gen)
            snap = sess.snapshot()
            self.assertEqual(snap["cmd_throttle"], 0)
            self.assertTrue(snap["telemetry"]["failsafe"])
        finally:
            sess.close()

    def test_simcar_turn_angle_ccw_sign_and_ackermann_restore(self):
        sim = SimCar(car="akeman", auto_loop=False)
        sess = CarSession()
        try:
            sess.connect("demo://akeman", sim_car=sim)
            self.assertTrue(sess.enter_link_and_arm())
            self.assertTrue(sess.snapshot()["telemetry"]["steer_ackermann"])

            # 左转 +90° (CCW+) -> +9000 cdeg；AkeMan 自动切差速，结束后恢复 AK
            rsp = sess.turn_angle(9000, max_speed_pct=50, timeout_ms=4000)
            self.assertEqual(rsp["payload"][0], proto.RESULT_OK)
            for _ in range(300):
                sim.step(10)
                if sess.snapshot()["telemetry"]["maneuver_state"] == proto.MANEUVER_DONE:
                    break
            tel = sess.snapshot()["telemetry"]
            self.assertEqual(tel["maneuver_state"], proto.MANEUVER_DONE)
            self.assertAlmostEqual(tel["yaw_deg"], 90.0, delta=3.0)
            self.assertTrue(tel["steer_ackermann"])

            # 右转 -45° (CW-) -> -4500 cdeg；从 +90° 回到 ~+45°
            rsp2 = sess.turn_angle(-4500, max_speed_pct=50, timeout_ms=4000)
            self.assertEqual(rsp2["payload"][0], proto.RESULT_OK)
            for _ in range(300):
                sim.step(10)
                if sess.snapshot()["telemetry"]["maneuver_state"] == proto.MANEUVER_DONE:
                    break
            tel2 = sess.snapshot()["telemetry"]
            self.assertEqual(tel2["maneuver_state"], proto.MANEUVER_DONE)
            self.assertAlmostEqual(tel2["yaw_deg"], 45.0, delta=3.0)
        finally:
            sess.close()

    def test_simcar_drive_dist_and_obstacle_abort(self):
        sim = SimCar(car="akeman", auto_loop=False)
        sess = CarSession()
        try:
            sess.connect("demo://akeman", sim_car=sim)
            self.assertTrue(sess.enter_link_and_arm())
            rsp = sess.drive_distance(400, max_speed_pct=40, hold_heading=True, timeout_ms=5000)
            self.assertEqual(rsp["payload"][0], proto.RESULT_OK)
            for _ in range(400):
                sim.step(10)
                if sess.snapshot()["telemetry"]["maneuver_state"] == proto.MANEUVER_DONE:
                    break
            self.assertEqual(sess.snapshot()["telemetry"]["maneuver_state"], proto.MANEUVER_DONE)

            # 注入前方 200mm 障碍，正向定距立即安全中止
            sim.set_obstacle_distance(200)
            rsp2 = sess.drive_distance(400, max_speed_pct=40, hold_heading=True, timeout_ms=5000)
            self.assertEqual(rsp2["payload"][0], proto.RESULT_OK)
            for _ in range(20):
                sim.step(10)
            self.assertEqual(sess.snapshot()["telemetry"]["maneuver_state"], proto.MANEUVER_ABORTED)
        finally:
            sess.close()

    def test_exporter_go_and_csv(self):
        sess = CarSession()
        try:
            sess.connect("demo://akeman")
            time.sleep(0.15)
            snippet = sess.build_go_config_snippet()
            self.assertIn("control.SpeedConfig", snippet)
            self.assertIn("akeman", snippet)
            with tempfile.TemporaryDirectory() as td:
                csv_path = Path(td) / "tel.csv"
                n = sess.export_csv(str(csv_path))
                self.assertGreater(n, 0)
                text = csv_path.read_text(encoding="utf-8")
                self.assertIn("uptime_ms16", text)
                self.assertIn("steer_deg", text)
        finally:
            sess.close()


class AutoTuneSharedSessionTest(unittest.TestCase):
    def test_uptime_ms16_unwrap(self):
        prev, acc = autotune.unwrap_uptime_ms16(None, 65450, 0)
        self.assertEqual(acc, 0)
        prev, acc = autotune.unwrap_uptime_ms16(prev, 65500, acc)
        self.assertEqual(acc, 50)
        prev, acc = autotune.unwrap_uptime_ms16(prev, 44, acc)  # 65536 回绕
        self.assertEqual(acc, 130)

    def test_offline_simulated_plant(self):
        res = autotune.run_autotune(autotune.SimulatedPlant(), duration_s=1.2)
        self.assertGreater(res["model_left"]["max_pulses_50ms"], 200)
        self.assertLess(res["best"]["steady_err_pct"], 15.0)
        self.assertIn("control.SpeedConfig", res["go_snippet"])

    def test_demo_session_autotune_stays_connected_and_no_crash(self):
        sess = CarSession()
        try:
            sess.connect("demo://akeman")
            time.sleep(0.15)
            target = autotune.SessionTarget(sess)
            res = autotune.run_autotune(target, duration_s=0.6)
            # 全程不中断连接，且成功辨识出合理参数
            self.assertTrue(sess.connected)
            self.assertGreater(res["model_left"]["max_pulses_50ms"], 200)
            self.assertIn("best", res)
        finally:
            sess.close()

    def test_session_autotune_cancel_by_emergency_stop(self):
        sess = CarSession()
        try:
            sess.connect("demo://akeman")
            time.sleep(0.15)
            self.assertTrue(sess.start_autotune(duration_s=1.5))
            time.sleep(0.12)
            self.assertTrue(sess.snapshot()["autotune"]["running"])
            self.assertTrue(sess.connected)
            # 急停立即取消 Auto-Tune 且不断开连接
            sess.emergency_stop()
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and sess.snapshot()["autotune"]["running"]:
                time.sleep(0.02)
            self.assertFalse(sess.snapshot()["autotune"]["running"])
            self.assertTrue(sess.connected)
            self.assertIn("中止", sess.snapshot()["autotune"]["status"])
        finally:
            sess.close()


if __name__ == "__main__":
    unittest.main()
