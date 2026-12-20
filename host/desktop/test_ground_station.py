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


    def test_drain_real_protocol_telemetry_frame(self):
        import protocol as proto
        from client import FrameEvent

        payload = proto.encode_telemetry_payload(
            mode=3, flags=0x53, throttle=25, turn=-10,
            dist=420, ir=0x01, line=0x04, yaw=1234, speed_l=1800, speed_r=1750,
        )
        pkt = {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 1, "payload": payload}
        self.gs.client.events.put(FrameEvent("rx", pkt, time.time()))
        self.gs._drain_serial()
        tel = self.gs.snapshot()["telemetry"]
        self.assertEqual(tel["mode"], 3)
        self.assertEqual(tel["distance_mm"], 420)
        self.assertEqual(tel["ir_mask"], 0x01)
        self.assertEqual(tel["line_mask"], 0x04)
        self.assertAlmostEqual(tel["yaw_deg"], 12.34, places=2)
        self.assertEqual(tel["speed_l"], 1800)
        self.assertEqual(tel["speed_r"], 1750)

    def test_get_status_rsp_and_link_grace_window(self):
        import protocol as proto
        from client import FrameEvent

        # 1. GetStatus 响应同步 level/mode/armed
        rsp_payload = bytes([proto.RESULT_OK, 1, 1, 65, 0x13])
        pkt = {"type": proto.TYPE_RSP, "dev": proto.DEV_SYSTEM, "cmd": proto.CMD_SYSTEM_STATUS, "seq": 2, "payload": rsp_payload}
        self.gs.client.events.put(FrameEvent("rx", pkt, time.time()))
        self.gs._drain_serial()
        snap = self.gs.snapshot()
        self.assertEqual(snap["level"], 65)
        self.assertEqual(snap["telemetry"]["mode"], 1)
        self.assertTrue(snap["telemetry"]["armed"])

        # 2. Offboard+Arm 刚开启的 1.0s 宽限期内，在途旧遥测帧（mode=0）不应误关 uart_drive
        self.gs.enter_link_and_arm()
        stale_tel = proto.encode_telemetry_payload(0, 0x02, 0, 0, 500, 0, 0, 0, 0, 0)
        tel_pkt = {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 3, "payload": stale_tel}
        self.gs.client.events.put(FrameEvent("rx", tel_pkt, time.time()))
        self.gs._drain_serial()
        self.assertTrue(self.gs.snapshot()["uart_drive"])

    def test_set_heading_pi_updates_snapshot_and_snippet(self):
        self.gs.set_heading_pi(160, 35, 120)
        self.gs.set_line_pid(280, 10, 650)
        self.assertEqual(self.gs.snapshot()["heading_pi"], [160, 35, 120])
        snip = self.gs.build_go_config_snippet()
        self.assertIn("HeadingHoldKp:               160,", snip)
        self.assertIn("HeadingHoldKi:               35,", snip)
        self.assertIn("LineKp:                      280,", snip)
        self.assertIn("LineKd:                      650,", snip)

    def test_steering_pulse_center_and_monotonic_log_seq(self):
        self.gs.set_steering_pulse(1850)
        snap = self.gs.snapshot()
        self.assertEqual(snap["steer_pulse"], 1850)
        self.assertGreater(snap["steer_angle"], 100)

        self.gs.center_steering()
        snap2 = self.gs.snapshot()
        self.assertEqual(snap2["steer_angle"], 90)
        self.assertEqual(snap2["steer_pulse"], 1500)

        # 验证超过 deque(maxlen=200) 后 log_seq 仍单调递增，UI 日志不会卡死
        seq_before = snap2["log_seq"]
        for i in range(215):
            with self.gs._lock:
                self.gs._append_log("SYS", f"msg-{i}")
        snap3 = self.gs.snapshot()
        self.assertEqual(snap3["log_seq"], seq_before + 215)
        self.assertEqual(snap3["logs"][-1]["msg"], "msg-214")

        self.gs.clear_logs()
        snap4 = self.gs.snapshot()
        self.assertEqual(snap4["logs"], [])
        self.assertGreater(snap4["log_seq"], snap3["log_seq"])

    def test_set_gimbal_angle_and_arm_clears_stale_wheels(self):
        # 回归：set_gimbal_angle 必须使用 CMD_STEERING_SET_GIMBAL，不得抛出 AttributeError
        self.gs.set_gimbal_angle(80, 110)
        # 回归：enter_link_and_arm 必须清零残留轮速与 wheel_mode，防止解锁后意外蹿车
        self.gs.set_wheel_target(40, -40)
        self.gs.enter_link_and_arm()
        self.assertFalse(self.gs.wheel_mode)
        self.assertEqual(self.gs.cmd_wheel_l, 0)
        self.assertEqual(self.gs.cmd_wheel_r, 0)

    def test_set_agent_vision_payload_and_agent_error_event(self):
        from client import FrameEvent

        sent = []
        self.gs.client.send_agent_cmd = lambda cmd: sent.append(cmd)
        self.gs.set_agent_vision(vision_mode="detect")
        self.gs.set_agent_vision(vision_mode="track", track_mode="cascade", yaw_kp=72.5)
        self.assertEqual(sent[0], {"op": "set_vision", "vision_mode": "detect"})
        self.assertEqual(
            sent[1],
            {"op": "set_vision", "vision_mode": "track", "track_mode": "cascade", "yaw_kp": 72.5},
        )

        # AgentRsp{ok:false} 推送的错误事件应记入 ERR 日志，但不得误关已开启的 uart_drive
        self.gs.enter_link_and_arm()
        self.gs.client.events.put(FrameEvent("err", {"error": "Agent: detector not loaded", "agent_rsp": True}, time.time()))
        self.gs._drain_serial()
        snap = self.gs.snapshot()
        self.assertTrue(snap["uart_drive"])
        self.assertTrue(any(x["tag"] == "ERR" and "detector not loaded" in x["msg"] for x in snap["logs"]))

if __name__ == "__main__":
    unittest.main()
