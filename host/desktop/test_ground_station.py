import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import protocol as proto
from client import FrameEvent
from ground_station import GroundStation
from ui.styles import DARK_QSS, caps_ui_state, permission_state, ui_control_matrix


class GroundStationTest(unittest.TestCase):
    def setUp(self):
        self.gs = GroundStation()
        self.sent = []
        self._is_connected = True
        self._is_udp = False
        self._agent_state = None
        self.gs.port = "/dev/ttyUSB0"
        self.gs.fw_caps = 0x01FF
        self._patches = [
            mock.patch.object(
                type(self.gs.client),
                "connected",
                new_callable=mock.PropertyMock,
                side_effect=lambda: self._is_connected,
            ),
            mock.patch.object(
                type(self.gs.client),
                "is_udp",
                new_callable=mock.PropertyMock,
                side_effect=lambda: self._is_udp,
            ),
            mock.patch.object(
                self.gs.client,
                "latest_agent_state",
                side_effect=lambda: self._agent_state,
            ),
            mock.patch.object(
                self.gs.client,
                "send",
                side_effect=self._fake_send,
            ),
            mock.patch.object(
                self.gs.client,
                "disconnect",
                side_effect=self._fake_disconnect,
            ),
        ]
        for p in self._patches:
            p.start()

    def _fake_send(self, dev: int, cmd: int, payload: bytes = b"") -> int:
        self.sent.append((dev, cmd, payload))
        return len(self.sent)

    def _fake_disconnect(self) -> None:
        self._is_connected = False

    def tearDown(self):
        self.gs.close()
        for p in reversed(self._patches):
            p.stop()

    def test_link_arm_drive_and_emergency_stop(self):
        ok = self.gs.enter_link_and_arm()
        self.assertTrue(ok)
        self.gs.set_drive_target(50, 20)
        snap = self.gs.snapshot()
        self.assertTrue(snap["connected"])
        self.assertTrue(snap["uart_drive"])
        self.assertEqual(snap["cmd_throttle"], 50)
        self.assertEqual(snap["cmd_turn"], 20)
        self.assertEqual(
            self.sent[:3],
            [
                (proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, b"\x03"),
                (proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, b"\x01"),
                (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_DRIVE, b"\x00\x00"),
            ],
        )
        self.assertIn((proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_DRIVE, bytes([50, 20])), self.sent)

        self.gs.emergency_stop()
        snap2 = self.gs.snapshot()
        self.assertFalse(snap2["uart_drive"])
        self.assertEqual(snap2["cmd_throttle"], 0)
        self.assertEqual(snap2["cmd_turn"], 0)
        self.assertEqual(self.sent[-1], (proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP, b""))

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

        payload = proto.encode_telemetry_payload(
            mode=3, flags=proto.FLAG_ARMED | proto.FLAG_LINK, throttle=10, turn=0,
            dist=600, ir=0, line=0, yaw=150, speed_l=400, speed_r=410,
        )
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 1, "payload": payload,
        }, time.time()))
        self.gs._drain_serial()

        with tempfile.TemporaryDirectory() as td:
            out_csv = Path(td) / "tel.csv"
            rows = self.gs.export_csv(str(out_csv))
            self.assertGreaterEqual(rows, 1)
            self.assertTrue(out_csv.exists())

    def test_drain_real_protocol_telemetry_frame(self):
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
        # 1. GetStatus 响应同步 level/mode/armed；非 Offboard 已武装时允许直接切入 Offboard+Arm（固件 SetMode 自动先撤防）
        rsp_payload = bytes([proto.RESULT_OK, 1, 1, 65, 0x13])
        pkt = {"type": proto.TYPE_RSP, "dev": proto.DEV_SYSTEM, "cmd": proto.CMD_SYSTEM_STATUS, "seq": 2, "payload": rsp_payload}
        self.gs.client.events.put(FrameEvent("rx", pkt, time.time()))
        self.gs._drain_serial()
        snap = self.gs.snapshot()
        self.assertEqual(snap["level"], 65)
        self.assertEqual(snap["telemetry"]["mode"], 1)
        self.assertTrue(snap["telemetry"]["armed"])
        self.assertTrue(self.gs.enter_link_and_arm())

        # 2. 1.0s 宽限期内在途旧遥测帧（mode=0）不应误关 uart_drive
        stale_tel = proto.encode_telemetry_payload(0, 0x02, 0, 0, 500, 0, 0, 0, 0, 0)
        tel_pkt = {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 4, "payload": stale_tel}
        self.gs.client.events.put(FrameEvent("rx", tel_pkt, time.time()))
        self.gs._drain_serial()
        self.assertTrue(self.gs.snapshot()["uart_drive"])

    def test_enter_link_and_arm_guardrails(self):
        # 1. 未连接
        self._is_connected = False
        self.assertFalse(self.gs.enter_link_and_arm())
        self.assertFalse(self.gs.snapshot()["uart_drive"])
        self.assertEqual(self.gs.snapshot()["last_cmd_reject"]["result"], "NOT_CONNECTED")
        self.assertEqual(self.sent, [])

        # 2. OwnerVision 接管期间
        self._is_connected = True
        self._is_udp = True
        self._agent_state = {"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"}
        self.assertFalse(self.gs.enter_link_and_arm())
        self.assertFalse(self.gs.snapshot()["uart_drive"])
        self.assertEqual(self.gs.snapshot()["last_cmd_reject"]["result"], "BUSY")
        self.assertEqual(self.sent, [])

        # 3. CAP_OFFBOARD=0 裁剪固件
        self._is_udp = False
        self._agent_state = None
        self.gs.fw_caps = 0x00FF
        self.assertFalse(self.gs.enter_link_and_arm())
        self.assertFalse(self.gs.snapshot()["uart_drive"])
        self.assertEqual(self.gs.snapshot()["last_cmd_reject"]["result"], "UNSUPPORTED")
        self.assertEqual(self.sent, [])

    def test_non_ok_rsp_logged_as_warn_with_readable_cmd_and_last_cmd_reject(self):
        self.gs.set_ready(True)
        seq = len(self.sent)
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP,
            "dev": proto.DEV_SYSTEM,
            "cmd": proto.CMD_SYSTEM_SET_READY,
            "seq": seq,
            "payload": bytes([proto.RESULT_NOT_ARMED]),
        }, time.time()))
        self.gs._drain_serial()
        snap = self.gs.snapshot()
        self.assertFalse(snap["uart_drive"])
        self.assertIsNotNone(snap["last_cmd_reject"])
        self.assertEqual(snap["last_cmd_reject"]["cmd"], "SetReady(1)")
        self.assertEqual(snap["last_cmd_reject"]["result"], "NOT_ARMED")
        self.assertTrue(any(
            x["tag"] == "WARN" and "SetReady(1)" in x["msg"] and "NOT_ARMED" in x["msg"]
            for x in snap["logs"]
        ))

    def test_write_methods_require_connection_without_cache_pollution(self):
        self._is_connected = False
        orig_level = self.gs.level
        orig_pid = list(self.gs.speed_pid)
        orig_cl = self.gs.closed_loop
        orig_steer = self.gs.steer_angle
        orig_sonar = self.gs.sonar_angle
        orig_tel = self.gs.telemetry_enabled

        for fn in (
            lambda: self.gs.set_level(77),
            lambda: self.gs.set_speed_pid(333, 44, 5),
            lambda: self.gs.set_closed_loop(not orig_cl),
            lambda: self.gs.set_steering_angle(120),
            lambda: self.gs.set_steering_pulse(1700),
            lambda: self.gs.center_steering(),
            lambda: self.gs.set_sonar_angle(45),
            lambda: self.gs.set_telemetry(not orig_tel),
            lambda: self.gs.reset_yaw(),
            lambda: self.gs.ping(),
        ):
            with self.assertRaises(RuntimeError):
                fn()

        self.assertEqual(self.gs.level, orig_level)
        self.assertEqual(self.gs.speed_pid, orig_pid)
        self.assertEqual(self.gs.closed_loop, orig_cl)
        self.assertEqual(self.gs.steer_angle, orig_steer)
        self.assertEqual(self.gs.sonar_angle, orig_sonar)
        self.assertEqual(self.gs.telemetry_enabled, orig_tel)

    def test_set_heading_pi_updates_snapshot_and_snippet(self):
        self.gs.set_heading_pi(160, 35, 120)
        self.gs.set_line_pid(280, 10, 650)
        self.assertEqual(self.gs.snapshot()["heading_pi"], [160, 35, 120])
        snip = self.gs.build_go_config_snippet()
        self.assertIn("Heading: control.HeadingHoldConfig{", snip)
        self.assertIn("Kp:               160,", snip)
        self.assertIn("Ki:               35,", snip)
        self.assertIn("Line: control.LineConfig{", snip)
        self.assertIn("Kp: 280,", snip)
        self.assertIn("Kd: 650,", snip)
        # fw_caps=0x01FF 含 CAP_STEER_SERVO → akeman 冷字段
        self.assertIn("MaxTurn:          25,", snip)
        self.assertIn("SlewLimit:       25,", snip)

        self.gs.fw_caps = 0x01FE  # arcade：无 CAP_STEER_SERVO
        snip_ar = self.gs.build_go_config_snippet()
        self.assertIn("MaxTurn:          15,", snip_ar)
        self.assertIn("SlewLimit:       30,", snip_ar)

    def test_steering_pulse_center_and_monotonic_log_seq(self):
        # P0-1 修复：set_steering_pulse 只更新 steer_pulse，不得按 500..2500µs 假算污染 steer_angle；
        # set_steering_angle 同样只更新 steer_angle，不得污染 steer_pulse。
        self.gs.set_steering_pulse(1850)
        snap = self.gs.snapshot()
        self.assertEqual(snap["steer_pulse"], 1850)
        self.assertEqual(snap["steer_angle"], 90)

        self.gs.set_steering_angle(120)
        snap_ang = self.gs.snapshot()
        self.assertEqual(snap_ang["steer_angle"], 120)
        self.assertEqual(snap_ang["steer_pulse"], 1850)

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
        self.assertEqual(self.sent[-1], (proto.DEV_STEERING, proto.CMD_STEERING_SET_GIMBAL, bytes([80, 110])))
        # 回归：enter_link_and_arm 必须清零残留轮速与 wheel_mode，防止解锁后意外蹿车
        self.gs.set_wheel_target(40, -40)
        self.assertTrue(self.gs.enter_link_and_arm())
        self.assertFalse(self.gs.wheel_mode)
        self.assertEqual(self.gs.cmd_wheel_l, 0)
        self.assertEqual(self.gs.cmd_wheel_r, 0)

    def test_set_agent_vision_payload_and_agent_error_event(self):
        sent = []
        self.gs.client.send_agent_cmd = lambda cmd: sent.append(cmd)
        self.gs.set_agent_vision(vision_mode="detect")
        self.gs.set_agent_vision(vision_mode="track", track_mode="cascade", yaw_kp=72.5)
        self.assertEqual(sent[0], {"op": "set_vision", "vision_mode": "detect"})
        self.assertEqual(
            sent[1],
            {"op": "set_vision", "vision_mode": "track", "track_mode": "cascade", "yaw_kp": 72.5},
        )

        # AgentRsp{ok:false} 推送的错误事件应记入 ERR 日志与 last_cmd_reject，但不得误关已开启的 uart_drive
        self.assertTrue(self.gs.enter_link_and_arm())
        self.gs.client.events.put(FrameEvent("err", {"error": "Agent: detector not loaded", "agent_rsp": True}, time.time()))
        self.gs._drain_serial()
        snap = self.gs.snapshot()
        self.assertTrue(snap["uart_drive"])
        self.assertTrue(any(x["tag"] == "ERR" and "detector not loaded" in x["msg"] for x in snap["logs"]))
        self.assertIsNotNone(snap["last_cmd_reject"])
        self.assertIn("detector not loaded", snap["last_cmd_reject"]["msg"])

    def test_pitch_with_gimbal_does_not_pollute_steer_angle_and_maps_flags2(self):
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
        self.gs.disconnect()
        self._is_connected = True
        self.sent.clear()
        tel_payload = proto.encode_telemetry_payload(0, proto.FLAG_PS2_OK, 0, 0, 500, 0, 0, 0, 0, 0)
        tel_pkt = {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 1, "payload": tel_payload}
        self.gs.client.events.put(FrameEvent("rx", tel_pkt, time.time()))
        self.gs._drain_serial()
        self.assertEqual(self.sent, [(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS, b"")])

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
        self.assertEqual(len(self.sent), 1)

    def test_caps_ui_state_matrix_and_checkbox_qss_zero_qt(self):
        self.assertIn("QCheckBox::indicator", DARK_QSS)

        base_tel = {
            "mode": 0, "mode_name": "RC", "armed": False, "failsafe": False,
            "has_ext": True, "flags2": proto.FLAG2_STEER_ACKERMANN | proto.FLAG2_HAS_GIMBAL_YAW,
            "pwm_l": 0, "pwm_r": 0,
        }
        # 1. AkeMan (0x01FF): 全外设 + AK 胶囊 + 未武装可切换
        st_ak = caps_ui_state({"connected": True, "fw_caps": 0x01FF, "telemetry": base_tel})
        self.assertTrue(st_ak["known"])
        self.assertTrue(st_ak["steer_servo"])
        self.assertTrue(st_ak["can_switch_steer"])
        self.assertEqual(st_ak["steer_pill"][0], "转向 AK")
        self.assertTrue(all(st_ak["mode_enabled"].values()))

        # 2. AkeMan 切 AR + 已武装 RC：静止允许切换，行进中（pwm 非零）禁止切换
        st_ar_still = caps_ui_state({
            "connected": True, "fw_caps": 0x01FF,
            "telemetry": {**base_tel, "armed": True, "flags2": proto.FLAG2_HAS_GIMBAL_YAW},
        })
        self.assertEqual(st_ar_still["steer_pill"][0], "转向 AR")
        self.assertTrue(st_ar_still["can_switch_steer"])

        st_ar_moving = caps_ui_state({
            "connected": True, "fw_caps": 0x01FF,
            "telemetry": {**base_tel, "armed": True, "pwm_l": 20, "pwm_r": 20, "flags2": proto.FLAG2_HAS_GIMBAL_YAW},
        })
        self.assertEqual(st_ar_moving["steer_pill"][0], "转向 AR")
        self.assertFalse(st_ar_moving["can_switch_steer"])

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

    def test_disconnect_resets_stale_telemetry_and_reject_state(self):
        # 1. 写入遥测历史与故障态、以及拒收告警
        tel_payload = proto.encode_telemetry_payload(
            3, proto.FLAG_ARMED | proto.FLAG_FAILSAFE, 40, 0, 500, 0, 0, 0, 100, 100,
        )
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 1, "payload": tel_payload,
        }, time.time()))
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP, "dev": proto.DEV_SYSTEM, "cmd": proto.CMD_SYSTEM_SET_READY, "seq": 2,
            "payload": bytes([proto.RESULT_NOT_ARMED]),
        }, time.time()))
        self.gs._drain_serial()
        self.assertTrue(self.gs.snapshot()["telemetry"]["failsafe"])
        self.assertGreater(len(self.gs.snapshot()["history"]["t"]), 0)
        self.assertIsNotNone(self.gs.snapshot()["last_cmd_reject"])

        # 2. 断开后所有旧遥测、历史、fw_caps 与拒收状态必须彻底清零
        self.gs.disconnect()
        snap = self.gs.snapshot()
        self.assertFalse(snap["connected"])
        self.assertFalse(snap["telemetry"]["armed"])
        self.assertFalse(snap["telemetry"]["failsafe"])
        self.assertEqual(snap["telemetry_rx_count"], 0)
        self.assertEqual(snap["history"]["t"], [])
        self.assertIsNone(snap["fw_caps"])
        self.assertIsNone(snap["last_cmd_reject"])

    def test_permission_and_caps_conflict_truth_table(self):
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

        # 3. OwnerVision + RC + Armed：视觉接管期间 write_ok 必须为 False；PC 接管下 RC + Armed 允许调参/切模式
        lvl, _, drive_ok, tune_ok = permission_state(snap(
            {"mode": 0, "mode_name": "RC", "armed": True, "failsafe": False},
            is_udp=True,
            agent={"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
        ))
        self.assertEqual((lvl, drive_ok, tune_ok), ("info", False, False))

        lvl, txt, drive_ok, tune_ok = permission_state(snap(
            {"mode": 0, "mode_name": "RC", "armed": True, "failsafe": False},
        ))
        self.assertEqual((lvl, drive_ok, tune_ok), ("info", False, True))
        self.assertIn("已武装", txt)

        # 4. CAP_OFFBOARD=0 裁剪固件：offboard=False、模式 3 禁用、横幅不误导
        s_no_off = snap({"mode": 0, "mode_name": "RC", "armed": False}, fw_caps=0x00FF)
        cs = caps_ui_state(s_no_off)
        self.assertFalse(cs["offboard"])
        self.assertFalse(cs["mode_enabled"][3])
        lvl, txt, drive_ok, tune_ok = permission_state(s_no_off)
        self.assertEqual((lvl, drive_ok, tune_ok), ("info", False, True))
        self.assertIn("CAP_OFFBOARD=0", txt)

    def test_ui_control_matrix_full_truth_table(self):
        def make_snap(tel_ov=None, **kw):
            tel = {
                "mode": 0, "mode_name": "RC", "armed": False, "failsafe": False,
                "has_ext": True, "flags2": proto.FLAG2_STEER_ACKERMANN | proto.FLAG2_HAS_GIMBAL_YAW,
                "pwm_l": 0, "pwm_r": 0,
            }
            if tel_ov:
                tel.update(tel_ov)
            base = {
                "connected": True, "is_udp": False, "uart_drive": False, "agent": None,
                "fw_caps": 0x01FF, "cmd_throttle": 0, "cmd_turn": 0,
                "cmd_wheel_l": 0, "cmd_wheel_r": 0,
                "autotune": {"running": False},
                "telemetry": tel,
            }
            base.update(kw)
            return base

        # 1. 未连接：全部设备写/读/急停按钮禁用，仅离线仿真 Auto-Tune 可用
        m_disc = ui_control_matrix(make_snap(connected=False))
        for k in (
            "stop", "read", "disarm", "offboard_arm", "steer_switch", "tune",
            "steer_controls", "gimbal_controls", "sonar_controls",
            "imu_controls", "line_controls", "encoder_controls",
            "telemetry_toggle", "vision_stream", "vision_detect", "vision_track",
        ):
            self.assertFalse(m_disc[k][0], f"disconnected should disable {k}")
            self.assertTrue(m_disc[k][1], f"disconnected {k} must have reason")
        self.assertTrue(all(not m_disc["mode"][i][0] for i in range(4)))
        self.assertTrue(m_disc["autotune"][0])
        self.assertFalse(ui_control_matrix(make_snap(connected=False, autotune={"running": True}))["autotune"][0])

        # 2. RC 未武装：全量调参 + 四模式 + Offboard+Arm 开放；已未武装故 DISARM 禁用
        m_rc_dis = ui_control_matrix(make_snap({"mode": 0, "armed": False}))
        self.assertTrue(m_rc_dis["stop"][0])
        self.assertTrue(m_rc_dis["read"][0])
        self.assertFalse(m_rc_dis["disarm"][0])
        self.assertTrue(m_rc_dis["offboard_arm"][0])
        self.assertTrue(all(m_rc_dis["mode"][i][0] for i in range(4)))
        self.assertTrue(m_rc_dis["steer_switch"][0])
        self.assertTrue(m_rc_dis["tune"][0])
        self.assertTrue(m_rc_dis["telemetry_toggle"][0])
        self.assertTrue(m_rc_dis["autotune"][0])

        # 3. RC 已武装（静止）：调参 / 模式 / Offboard+Arm / TRACK / AK-AR 均开放；行进中（pwm 非零）仅禁切 AK/AR
        m_rc_arm = ui_control_matrix(make_snap(
            {"mode": 0, "armed": True, "pwm_l": 0, "pwm_r": 0},
            is_udp=True,
            agent={"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"},
        ))
        for k in (
            "stop", "read", "disarm", "telemetry_toggle", "vision_stream", "vision_detect",
            "offboard_arm", "steer_switch", "tune", "steer_controls",
            "gimbal_controls", "sonar_controls", "imu_controls",
            "line_controls", "encoder_controls", "autotune", "vision_track",
        ):
            self.assertTrue(m_rc_arm[k][0], f"RC+Armed (stationary) should enable {k}")
        self.assertTrue(all(m_rc_arm["mode"][i][0] for i in range(4)))

        m_rc_moving = ui_control_matrix(make_snap({"mode": 0, "armed": True, "pwm_l": 25, "pwm_r": 25}))
        self.assertFalse(m_rc_moving["steer_switch"][0])
        self.assertIn("静止", m_rc_moving["steer_switch"][1])
        self.assertTrue(m_rc_moving["tune"][0])
        self.assertTrue(all(m_rc_moving["mode"][i][0] for i in range(4)))

        # 4. Offboard 已武装：静止可切 AK/AR，行进中（pwm 或 cmd 非零）禁切 AK/AR
        m_off_still = ui_control_matrix(make_snap({"mode": 3, "armed": True, "pwm_l": 0, "pwm_r": 0}))
        self.assertTrue(m_off_still["steer_switch"][0])
        self.assertTrue(m_off_still["disarm"][0])
        self.assertTrue(m_off_still["tune"][0])

        m_off_pwm = ui_control_matrix(make_snap({"mode": 3, "armed": True, "pwm_l": 25, "pwm_r": 25}))
        self.assertFalse(m_off_pwm["steer_switch"][0])
        self.assertIn("静止", m_off_pwm["steer_switch"][1])
        self.assertNotEqual(m_off_still["flat_key"], m_off_pwm["flat_key"])

        m_off_cmd = ui_control_matrix(make_snap({"mode": 3, "armed": True}, cmd_throttle=15))
        self.assertFalse(m_off_cmd["steer_switch"][0])

        # 5. OwnerVision / TRACK：STOP / Ping / DISARM 保持可用，其余底盘/云台/调参/遥测开关全部锁定
        m_vis = ui_control_matrix(make_snap(
            {"mode": 3, "armed": True},
            is_udp=True,
            agent={"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
        ))
        self.assertTrue(m_vis["stop"][0])
        self.assertTrue(m_vis["read"][0])
        self.assertTrue(m_vis["disarm"][0])
        self.assertFalse(m_vis["drive_controls"][0])
        for k in (
            "offboard_arm", "steer_switch", "tune", "steer_controls",
            "gimbal_controls", "sonar_controls", "telemetry_toggle", "autotune",
        ):
            self.assertFalse(m_vis[k][0], f"OwnerVision should disable {k}")
        self.assertTrue(all(not m_vis["mode"][i][0] for i in range(4)))

        # 6. CAP_OFFBOARD=0：Offboard+Arm、模式3、TRACK 均禁用
        m_no_off = ui_control_matrix(make_snap(
            {"mode": 0, "armed": False},
            fw_caps=0x00FF,
            is_udp=True,
            agent={"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"},
        ))
        self.assertFalse(m_no_off["offboard_arm"][0])
        self.assertFalse(m_no_off["mode"][3][0])
        self.assertFalse(m_no_off["vision_track"][0])
        self.assertIn("CAP_OFFBOARD=0", m_no_off["vision_track"][1])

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

    def test_owner_vision_stops_keepalive_clears_targets_and_does_not_resurrect_on_pc_return(self):
        self._is_udp = True
        self._agent_state = {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"}
        self.assertTrue(self.gs.enter_link_and_arm())
        self.gs.set_drive_target(55, -25)
        self.assertTrue(self.gs.snapshot()["uart_drive"])
        self.sent.clear()

        # 远端/Agent 状态切入 OwnerVision/TRACK，而 STM32 遥测仍处于 Offboard + Armed
        self._agent_state = {"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"}
        offboard_armed_tel = proto.encode_telemetry_payload(
            3, proto.FLAG_ARMED | proto.FLAG_LINK, 15, 5, 600, 0, 0, 0, 200, 200,
        )
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY,
            "seq": 10, "payload": offboard_armed_tel,
        }, time.time()))
        self.gs._drain_serial()

        snap = self.gs.snapshot()
        self.assertFalse(snap["uart_drive"])
        self.assertEqual((snap["cmd_throttle"], snap["cmd_turn"], snap["cmd_wheel_l"], snap["cmd_wheel_r"]), (0, 0, 0, 0))
        # 首帧遥测仅允许触发只读 System.GetStatus 探测，绝不发送任何底盘驱动帧
        self.assertFalse(any(dev == proto.DEV_CHASSIS for dev, _cmd, _payload in self.sent))
        self.sent.clear()

        # 视觉接管期间 150ms 保活刷新与迟到的运动目标均不得再发 SetDrive/SetWheel，也不得写入残留速度
        with self.gs._tx_lock:
            self.gs._flush_drive_locked()
        self.gs.set_drive_target(40, 20)
        self.gs.set_wheel_target(30, -30)
        self.assertEqual(self.sent, [])
        snap_vis = self.gs.snapshot()
        self.assertEqual((snap_vis["cmd_throttle"], snap_vis["cmd_turn"], snap_vis["cmd_wheel_l"], snap_vis["cmd_wheel_r"]), (0, 0, 0, 0))

        # 切回 OwnerPC 后，保活保持关闭且不会复活历史速度目标
        self._agent_state = {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"}
        with self.gs._tx_lock:
            self.gs._flush_drive_locked()
        self.assertEqual(self.sent, [])
        snap_pc = self.gs.snapshot()
        self.assertFalse(snap_pc["uart_drive"])
        self.assertEqual((snap_pc["cmd_throttle"], snap_pc["cmd_turn"]), (0, 0))

    def test_local_track_or_vision_owner_request_stops_drive_before_agent_rsp(self):
        self._is_udp = True
        self._agent_state = {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"}
        agent_cmds = []
        self.gs.client.send_agent_cmd = lambda cmd: agent_cmds.append(cmd)

        # 1. set_agent_vision(vision_mode="track") 在 AgentRsp 回传前即停保活并清零目标
        self.assertTrue(self.gs.enter_link_and_arm())
        self.gs.set_drive_target(45, 15)
        self.sent.clear()
        self.gs.set_agent_vision(vision_mode="track")
        self.assertEqual(agent_cmds[-1], {"op": "set_vision", "vision_mode": "track"})
        snap = self.gs.snapshot()
        self.assertFalse(snap["uart_drive"])
        self.assertEqual((snap["cmd_throttle"], snap["cmd_turn"]), (0, 0))
        with self.gs._tx_lock:
            self.gs._flush_drive_locked()
        self.assertEqual(self.sent, [])

        # 2. set_agent_owner("vision") 同样立即停保活并清零轮速目标
        self.assertTrue(self.gs.enter_link_and_arm())
        self.gs.set_wheel_target(35, -35)
        self.sent.clear()
        self.gs.set_agent_owner("vision")
        self.assertEqual(agent_cmds[-1], {"op": "set_owner", "owner": "vision"})
        snap2 = self.gs.snapshot()
        self.assertFalse(snap2["uart_drive"])
        self.assertFalse(snap2["wheel_mode"])
        self.assertEqual((snap2["cmd_wheel_l"], snap2["cmd_wheel_r"]), (0, 0))
        with self.gs._tx_lock:
            self.gs._flush_drive_locked()
        self.assertEqual(self.sent, [])

    def test_in_flight_enter_link_and_arm_aborts_if_owner_vision_arrives(self):
        self._is_udp = True
        self._agent_state = {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"}
        orig_set_ready = self.gs.set_ready

        def racy_set_ready(armed: bool) -> None:
            orig_set_ready(armed)
            self._agent_state = {"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"}

        self.gs.set_ready = racy_set_ready
        try:
            ok = self.gs.enter_link_and_arm()
        finally:
            self.gs.set_ready = orig_set_ready
        self.assertFalse(ok)
        self.assertFalse(self.gs.snapshot()["uart_drive"])
        self.assertFalse(any(
            dev == proto.DEV_CHASSIS and cmd in (proto.CMD_CHASSIS_SET_DRIVE, proto.CMD_CHASSIS_SET_WHEEL)
            for dev, cmd, _ in self.sent
        ))

    def test_udp_drive_busy_fallback_stops_drive_without_false_stop_on_normal_rejects(self):
        self._is_udp = True
        self._agent_state = {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"}
        self.assertTrue(self.gs.enter_link_and_arm())
        self.gs.set_drive_target(30, 10)
        old_drive_seq = len(self.sent)

        # 1. 普通写命令拒收（如行进中切换转向策略 Chassis.SetSteer -> BUSY）不得误停 uart_drive
        self.gs.set_steer_strategy(True)
        steer_seq = len(self.sent)
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP,
            "dev": proto.DEV_CHASSIS,
            "cmd": proto.CMD_CHASSIS_SET_STEER,
            "seq": steer_seq,
            "payload": bytes([proto.RESULT_BUSY]),
        }, time.time()))
        self.gs._drain_serial()
        self.assertTrue(self.gs.snapshot()["uart_drive"])
        self.assertEqual(self.gs.snapshot()["cmd_throttle"], 30)

        # 2. 旧驾驶代次的在途 SetDrive -> BUSY 不得误杀新开启的 Offboard+Arm 会话
        self.assertTrue(self.gs.enter_link_and_arm())
        self.gs.set_drive_target(25, 0)
        cur_drive_seq = len(self.sent)
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP,
            "dev": proto.DEV_CHASSIS,
            "cmd": proto.CMD_CHASSIS_SET_DRIVE,
            "seq": old_drive_seq,
            "payload": bytes([proto.RESULT_BUSY]),
        }, time.time()))
        self.gs._drain_serial()
        self.assertTrue(self.gs.snapshot()["uart_drive"])

        # 3. 串口直连（非 UDP）的 BUSY 不触发 UDP 仲裁兜底
        self._is_udp = False
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP,
            "dev": proto.DEV_CHASSIS,
            "cmd": proto.CMD_CHASSIS_SET_DRIVE,
            "seq": 250,
            "payload": bytes([proto.RESULT_BUSY]),
        }, time.time()))
        self.gs._drain_serial()
        self.assertTrue(self.gs.snapshot()["uart_drive"])

        # 4. UDP 当前驾驶代次 SetDrive -> BUSY（如 AgentRsp 丢包时）兜底立即停保活并清零目标
        self._is_udp = True
        self.gs.client.events.put(FrameEvent("rx", {
            "type": proto.TYPE_RSP,
            "dev": proto.DEV_CHASSIS,
            "cmd": proto.CMD_CHASSIS_SET_DRIVE,
            "seq": cur_drive_seq,
            "payload": bytes([proto.RESULT_BUSY]),
        }, time.time()))
        self.gs._drain_serial()
        snap = self.gs.snapshot()
        self.assertFalse(snap["uart_drive"])
        self.assertEqual((snap["cmd_throttle"], snap["cmd_turn"]), (0, 0))


if __name__ == "__main__":
    unittest.main()
