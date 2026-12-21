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
        # Demo fw_caps=0x01FF 含 CAP_STEER_SERVO → akeman 冷字段
        self.assertIn("HeadingHoldMaxTurn:          25,", snip)
        self.assertIn("SlewLimit:       25,", snip)

        self.gs.fw_caps = 0x01FE  # arcade：无 CAP_STEER_SERVO
        snip_ar = self.gs.build_go_config_snippet()
        self.assertIn("HeadingHoldMaxTurn:          15,", snip_ar)
        self.assertIn("SlewLimit:       30,", snip_ar)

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

    def test_pitch_with_gimbal_does_not_pollute_steer_angle_and_maps_flags2(self):
        import protocol as proto
        from client import FrameEvent

        self.gs.set_steering_angle(95)
        # 带二维云台时 pitch_deg=72 是云台俯仰角，绝不能覆盖 ch0 steer_angle
        p_gimbal = proto.encode_telemetry_payload(
            0, proto.FLAG_PS2_OK | proto.FLAG_IMU_OK, 0, 0, 500, 0, 0, 0, 0, 0,
            flags2=proto.FLAG2_CLOSED_LOOP | proto.FLAG2_HAS_GIMBAL_YAW | proto.FLAG2_STEER_ACKERMANN,
            pitch_deg=72, yaw_deg=108, sonar_deg=85,
        )
        pkt = {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 10, "payload": p_gimbal}
        self.gs.client.events.put(FrameEvent("rx", pkt, time.time()))
        self.gs._drain_serial()
        snap = self.gs.snapshot()
        self.assertEqual(snap["steer_angle"], 95)
        self.assertEqual(snap["sonar_angle"], 85)
        self.assertEqual(snap["telemetry"]["gimbal_yaw_deg"], 108)
        self.assertTrue(snap["telemetry"]["has_gimbal_yaw"])
        self.assertTrue(snap["telemetry"]["steer_ackermann"])

        # 无云台车型（FLAG2_HAS_GIMBAL_YAW=0）时 pitch_deg 才回填 steer_angle
        p_nogimbal = proto.encode_telemetry_payload(
            0, proto.FLAG_PS2_OK, 0, 0, 500, 0, 0, 0, 0, 0,
            flags2=proto.FLAG2_CLOSED_LOOP, pitch_deg=68, yaw_deg=0xFF, sonar_deg=90,
        )
        pkt2 = {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 11, "payload": p_nogimbal}
        self.gs.client.events.put(FrameEvent("rx", pkt2, time.time()))
        self.gs._drain_serial()
        snap2 = self.gs.snapshot()
        self.assertEqual(snap2["steer_angle"], 68)
        self.assertFalse(snap2["telemetry"]["has_gimbal_yaw"])
        self.assertFalse(snap2["telemetry"]["steer_ackermann"])

    def test_status_7b_caps_5b_legacy_compat_and_live_imu_bit(self):
        import protocol as proto
        from client import FrameEvent

        # 退出 Demo 模拟串口态，测试 5B 老固件与 7B 新固件响应解析
        self.gs.disconnect()
        self.gs.telemetry.flags = proto.FLAG_OBSTACLE  # bit3=1, bit4=0
        rsp5 = bytes([proto.RESULT_OK, 0, 0, 45, proto.FLAG_PS2_OK | proto.FLAG_IMU_OK])
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP, "dev": proto.DEV_SYSTEM, "cmd": proto.CMD_SYSTEM_STATUS,
            "seq": 1, "payload": rsp5,
        }, time.time()))
        self.gs._drain_serial()
        snap5 = self.gs.snapshot()
        self.assertIsNone(snap5["fw_caps"])
        self.assertTrue(snap5["telemetry"]["obstacle"])  # 保留遥测实时 bit3
        self.assertTrue(snap5["telemetry"]["imu_ok"])    # bit4 不再被旧掩码丢弃

        # 7B 新固件响应（arcade: 0x01FE，无 CAP_STEER_SERVO）
        rsp7 = bytes([proto.RESULT_OK, 3, 1, 50, proto.FLAG_ARMED | proto.FLAG_IMU_OK | proto.FLAG_LINK, 0x01, 0xFE])
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP, "dev": proto.DEV_SYSTEM, "cmd": proto.CMD_SYSTEM_STATUS,
            "seq": 2, "payload": rsp7,
        }, time.time()))
        self.gs._drain_serial()
        snap7 = self.gs.snapshot()
        self.assertEqual(snap7["fw_caps"], 0x01FE)
        self.assertTrue(snap7["telemetry"]["imu_ok"])
        self.assertTrue(snap7["telemetry"]["armed"])

    def test_auto_status_probe_triggers_once_after_first_telemetry_and_stops_on_5b(self):
        from unittest import mock
        import protocol as proto
        from client import FrameEvent

        self.gs.disconnect()
        sent = []
        self.gs.client.send = lambda dev, cmd, payload=b"": (sent.append((dev, cmd, payload)), len(sent))[1]
        with mock.patch.object(type(self.gs.client), "connected", new_callable=mock.PropertyMock, return_value=True):
            tel_payload = proto.encode_telemetry_payload(0, proto.FLAG_PS2_OK, 0, 0, 500, 0, 0, 0, 0, 0)
            tel_pkt = {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 1, "payload": tel_payload}
            self.gs.client.events.put(FrameEvent("rx", tel_pkt, time.time()))
            self.gs._drain_serial()
            self.assertEqual(sent, [(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS, b"")])

            # 收到老固件 5B GetStatus RSP 后，即使时间过去也不再重发自动探测
            rsp5 = bytes([proto.RESULT_OK, 0, 0, 40, proto.FLAG_PS2_OK])
            self.gs.client.events.put(FrameEvent("rx", {
                "type": proto.TYPE_RSP, "dev": proto.DEV_SYSTEM, "cmd": proto.CMD_SYSTEM_STATUS,
                "seq": 1, "payload": rsp5,
            }, time.time()))
            self.gs._drain_serial()
            self.gs._last_status_probe_mono -= 10.0
            self.gs.client.events.put(FrameEvent("rx", tel_pkt, time.time()))
            self.gs._drain_serial()
            self.assertEqual(len(sent), 1)

    def test_demo_24b_caps_and_steer_strategy_switch(self):
        snap = self.gs.snapshot()
        self.assertEqual(snap["fw_caps"], 0x01FF)
        time.sleep(0.15)
        snap = self.gs.snapshot()
        self.assertTrue(snap["telemetry"]["has_ext"])
        self.assertTrue(snap["telemetry"]["steer_ackermann"])
        self.assertTrue(snap["telemetry"]["has_gimbal_yaw"])

        self.gs.set_steer_strategy(False)
        time.sleep(0.15)
        self.assertFalse(self.gs.snapshot()["telemetry"]["steer_ackermann"])
        self.gs.set_steer_strategy(True)
        time.sleep(0.15)
        self.assertTrue(self.gs.snapshot()["telemetry"]["steer_ackermann"])

    def test_caps_ui_state_matrix_and_checkbox_qss_zero_qt(self):
        import protocol as proto
        from ui.styles import DARK_QSS, caps_ui_state

        self.assertIn("QCheckBox::indicator", DARK_QSS)

        base_tel = {
            "mode": 0, "mode_name": "RC", "armed": False, "failsafe": False,
            "has_ext": True, "flags2": proto.FLAG2_STEER_ACKERMANN | proto.FLAG2_HAS_GIMBAL_YAW,
        }
        # 1. AkeMan (0x01FF): 全外设 + AK 胶囊 + 未武装可切换
        st_ak = caps_ui_state({"connected": True, "fw_caps": 0x01FF, "telemetry": base_tel})
        self.assertTrue(st_ak["known"])
        self.assertTrue(st_ak["steer_servo"])
        self.assertTrue(st_ak["can_switch_steer"])
        self.assertEqual(st_ak["steer_pill"][0], "转向 AK")
        self.assertTrue(all(st_ak["mode_enabled"].values()))

        # 2. AkeMan 切 AR + 已武装 RC 不允许切换
        st_ar_busy = caps_ui_state({
            "connected": True, "fw_caps": 0x01FF,
            "telemetry": {**base_tel, "armed": True, "flags2": proto.FLAG2_HAS_GIMBAL_YAW},
        })
        self.assertEqual(st_ar_busy["steer_pill"][0], "转向 AR")
        self.assertFalse(st_ar_busy["can_switch_steer"])

        # 3. Arcade (0x01FE): 无 ch0 转向舵机，云台与声呐保持开启
        st_arcade = caps_ui_state({"connected": True, "fw_caps": 0x01FE, "telemetry": base_tel})
        self.assertTrue(st_arcade["known"])
        self.assertFalse(st_arcade["steer_servo"])
        self.assertTrue(st_arcade["gimbal"])
        self.assertTrue(st_arcade["sonar_servo"])
        self.assertFalse(st_arcade["can_switch_steer"])
        self.assertEqual(st_arcade["steer_pill"][0], "AR 差速")

        # 4. 老固件降级 (fw_caps=None): 全能力开放，不误锁
        st_legacy = caps_ui_state({"connected": True, "fw_caps": None, "telemetry": {**base_tel, "has_ext": False}})
        self.assertFalse(st_legacy["known"])
        self.assertTrue(st_legacy["steer_servo"])
        self.assertTrue(st_legacy["gimbal"])
        self.assertTrue(st_legacy["can_switch_steer"])
        self.assertEqual(st_legacy["steer_pill"][0], "转向 --")
        self.assertTrue(all(st_legacy["mode_enabled"].values()))

    def test_disconnect_resets_stale_telemetry_and_demo_arm_requires_offboard(self):
        # 1. Demo 下在 RC 模式直接 SetReady(1) 必须被拒（与真实固件一致）
        self.gs.set_mode(0)
        self.gs.set_ready(True)
        time.sleep(0.15)
        self.assertFalse(self.gs.snapshot()["telemetry"]["armed"])

        # 2. 进入 Offboard+Arm 产生遥测历史与急停 failsafe，断开后旧状态与曲线必须清零
        self.gs.enter_link_and_arm()
        self.gs.set_drive_target(50, 0)
        time.sleep(0.22)
        self.gs.emergency_stop()
        time.sleep(0.15)
        self.assertTrue(self.gs.snapshot()["telemetry"]["failsafe"])
        self.assertGreater(len(self.gs.snapshot()["history"]["t"]), 0)

        self.gs.disconnect()
        snap = self.gs.snapshot()
        self.assertFalse(snap["connected"])
        self.assertFalse(snap["telemetry"]["armed"])
        self.assertFalse(snap["telemetry"]["failsafe"])
        self.assertEqual(snap["telemetry_rx_count"], 0)
        self.assertEqual(snap["history"]["t"], [])
        self.assertIsNone(snap["fw_caps"])

    def test_permission_and_caps_conflict_truth_table(self):
        import protocol as proto
        from ui.styles import caps_ui_state, permission_state

        def snap(tel_ov=None, **kw):
            tel = {
                "mode": 3, "mode_name": "Offboard", "armed": True, "failsafe": False,
                "has_ext": True, "flags2": proto.FLAG2_STEER_ACKERMANN | proto.FLAG2_HAS_GIMBAL_YAW,
            }
            if tel_ov:
                tel.update(tel_ov)
            base = {"connected": True, "is_udp": False, "uart_drive": True, "agent": None, "fw_caps": 0x01FF, "telemetry": tel}
            base.update(kw)
            return base

        # 1. Failsafe + Armed 同现绝不能落入绿色 PERM_DRIVE
        lvl, txt, drive_ok, tune_ok = permission_state(snap({"failsafe": True, "armed": True, "mode": 3}))
        self.assertEqual((lvl, drive_ok, tune_ok), ("bad", False, True))
        self.assertIn("FAILSAFE", txt)

        # 2. Failsafe + OwnerVision：提示先切回 PC 接管
        lvl, txt, drive_ok, tune_ok = permission_state(snap(
            {"failsafe": True, "armed": False, "mode": 0, "mode_name": "RC"},
            is_udp=True,
            agent={"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
        ))
        self.assertEqual((lvl, drive_ok, tune_ok), ("bad", False, False))
        self.assertIn("切回 PC", txt)

        # 3. OwnerVision + RC + Armed：tune_ok 必须为 False（遵循 !armed || offboard）
        lvl, _, drive_ok, tune_ok = permission_state(snap(
            {"mode": 0, "mode_name": "RC", "armed": True, "failsafe": False},
            is_udp=True,
            agent={"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
        ))
        self.assertEqual((lvl, drive_ok, tune_ok), ("info", False, False))

        # 4. CAP_OFFBOARD=0 裁剪固件：offboard=False、模式 3 禁用、横幅不误导
        s_no_off = snap({"mode": 0, "mode_name": "RC", "armed": False}, fw_caps=0x00FF)
        cs = caps_ui_state(s_no_off)
        self.assertFalse(cs["offboard"])
        self.assertFalse(cs["mode_enabled"][3])
        lvl, txt, drive_ok, tune_ok = permission_state(s_no_off)
        self.assertEqual((lvl, drive_ok, tune_ok), ("info", False, True))
        self.assertIn("CAP_OFFBOARD=0", txt)

    def test_emergency_stop_prevents_in_flight_enter_link_and_arm(self):
        orig_set_ready = self.gs.set_ready

        def racy_set_ready(armed: bool) -> None:
            orig_set_ready(armed)
            # 模拟 set_ready 完成瞬间并发触发紧急停止
            self.gs.emergency_stop()

        self.gs.set_ready = racy_set_ready
        try:
            self.gs.enter_link_and_arm()
        finally:
            self.gs.set_ready = orig_set_ready
        self.assertFalse(self.gs.snapshot()["uart_drive"])

if __name__ == "__main__":
    unittest.main()
