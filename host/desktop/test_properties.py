"""host/desktop/test_properties.py — 零依赖确定性性质测试（覆盖 14 条历史 Bug 不变量 + CE-1~CE-10 反例回归）。"""

from __future__ import annotations

import itertools
import json
import math
import random
import struct
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

import autotune
import protocol as proto
import relay
from client import FrameEvent, parse_endpoint
from ground_station import GroundStation
from ui.styles import caps_ui_state, filter_keypoints, permission_state, ui_control_matrix, vision_ui_state
from voice.asr import AudioGate
from voice.context import ShortTermContext
from voice.demo_client import AKEMAN_CAPS, DemoCarClient
from voice.executor import SafetyValidator, StepExecutor, VoiceController, wrap180
from voice.planner import OllamaPlanner
from voice.rule_nlu import parse_rule_nlu
from voice.schema import VoiceLimits, VoicePlan
from voice.state_gate import check_pre_llm_gate


class _FakeClock:
    def __init__(self, t: float = 0.0) -> None:
        self.t = t

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += max(0.0, float(dt))


class PropertyTests(unittest.TestCase):
    """基于固定随机种子（random.Random）的 14 条全栈性质测试。"""

    # ------------------------------------------------------------------ Prop-1
    def test_prop01_telemetry_roundtrip_and_angle_pulse_orthogonality(self) -> None:
        rng = random.Random(202601)
        for _ in range(120):
            mode = rng.randint(0, 3)
            flags = rng.randint(0, 0xFF)
            thr = rng.randint(-100, 100)
            trn = rng.randint(-100, 100)
            dist = rng.choice([0, 20, 350, 1200, 0xFFFF, rng.randint(0, 65535)])
            ir = rng.randint(0, 3)
            line = rng.randint(0, 0x1F)
            yaw_cdeg = rng.randint(-18000, 18000)
            sl = rng.randint(-3000, 3000)
            sr = rng.randint(-3000, 3000)
            # 16B 基础帧双向可逆
            raw16 = proto.encode_telemetry_payload(
                mode, flags, thr, trn, dist, ir, line, yaw_cdeg, sl, sr
            )[:16]
            self.assertEqual(len(raw16), 16)
            d16 = proto.decode_telemetry(raw16)
            self.assertIsNotNone(d16)
            self.assertFalse(d16["has_ext"])
            self.assertEqual((d16["mode"], d16["flags"], d16["throttle"], d16["turn"]), (mode, flags, thr, trn))
            self.assertEqual((d16["distance_mm"], d16["yaw_cdeg"], d16["speed_l"], d16["speed_r"]), (dist, yaw_cdeg, sl, sr))

            # 24B 扩展帧双向可逆 + yaw_cdeg / gimbal_yaw_deg 正交不串台
            fs_reason = rng.randint(0, 6)
            level = rng.randint(0, 90)
            flags2 = rng.randint(0, 0xFF)
            pwm_l = rng.randint(-100, 100)
            pwm_r = rng.randint(-100, 100)
            pitch = rng.randint(0, 180)
            gyaw = rng.randint(0, 180)
            sonar = rng.randint(0, 180)
            raw24 = proto.encode_telemetry_payload(
                mode, flags, thr, trn, dist, ir, line, yaw_cdeg, sl, sr,
                failsafe_reason=fs_reason, level=level, flags2=flags2,
                pwm_l=pwm_l, pwm_r=pwm_r, pitch_deg=pitch, yaw_deg=gyaw, sonar_deg=sonar,
            )
            self.assertEqual(len(raw24), 24)
            d24 = proto.decode_telemetry(raw24)
            self.assertTrue(d24["has_ext"])
            self.assertEqual(d24["yaw_cdeg"], yaw_cdeg)
            self.assertEqual(d24["gimbal_yaw_deg"], gyaw)
            self.assertEqual((d24["pitch_deg"], d24["sonar_deg"], d24["pwm_l"], d24["pwm_r"]), (pitch, sonar, pwm_l, pwm_r))

        # 舵机 angle / pulse 命令编码正交性
        for ang, pulse in ((0, 500), (90, 1500), (180, 2500)):
            fa = proto.encode_request(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, 1, struct.pack(">B", ang))
            fp = proto.encode_request(proto.DEV_STEERING, proto.CMD_STEERING_SET_PULSE, 2, struct.pack(">H", pulse))
            pa = proto.Parser().feed(fa)[0]
            pp = proto.Parser().feed(fp)[0]
            self.assertEqual((pa["cmd"], pa["payload"]), (proto.CMD_STEERING_SET_ANGLE, struct.pack(">B", ang)))
            self.assertEqual((pp["cmd"], pp["payload"]), (proto.CMD_STEERING_SET_PULSE, struct.pack(">H", pulse)))

    # ------------------------------------------------------------------ Prop-2
    def test_prop02_parser_arbitrary_chunking_bad_ver_resync_and_invalid_sonar(self) -> None:
        rng = random.Random(202602)
        # CE-1 专项：假同步头 + 坏 VER + 大 LEN(<=MAX_PAYLOAD) 紧接合法帧绝不卡死
        good = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 7, b"")
        poison = proto.SYNC + bytes([0xFF, 0x01, 0x01, 0x01, 0x00, proto.MAX_PAYLOAD])
        pkts, noise = proto.Parser().feed_ex(poison + good)
        self.assertEqual(len(pkts), 1)
        self.assertEqual((pkts[0]["dev"], pkts[0]["cmd"], pkts[0]["seq"]), (proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 7))
        self.assertEqual(noise, poison)

        # 随机噪声 + 随机帧 + 随机切片大小流恒等性
        expected = []
        stream = bytearray()
        for seq in range(40):
            # 插入随机噪声（不含真 SYNC+VER 完整合法帧）
            nlen = rng.randint(0, 15)
            stream.extend(bytes(rng.randint(0, 255) for _ in range(nlen)))
            if seq % 5 == 0:
                stream.extend(proto.SYNC + bytes([0x99, 0, 0, 0, 0, rng.randint(10, proto.MAX_PAYLOAD)]))
            plen = rng.randint(0, 24)
            pl = bytes(rng.randint(0, 255) for _ in range(plen))
            frame = proto.encode_request(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_DRIVE, seq & 0xFF, pl)
            stream.extend(frame)
            expected.append((seq & 0xFF, pl))

        p = proto.Parser()
        got = []
        idx = 0
        while idx < len(stream):
            step = rng.randint(1, 13)
            pkts, _ = p.feed_ex(bytes(stream[idx : idx + step]))
            for pk in pkts:
                if pk["dev"] == proto.DEV_CHASSIS and pk["cmd"] == proto.CMD_CHASSIS_SET_DRIVE:
                    got.append((pk["seq"], pk["payload"]))
            idx += step
        self.assertEqual(got, expected)

        # 0xFFFF 无效声呐不变量：历史曲线记 NaN、快照导出 None
        gs = GroundStation(poll_interval_s=0.05)
        try:
            raw = proto.encode_telemetry_payload(0, 0, 0, 0, 0xFFFF, 0, 0, 0, 0, 0)
            tel = proto.decode_telemetry(raw)
            with gs._lock:
                gs._record_telemetry(
                    __import__("ground_station").TelemetrySnapshot.from_proto(tel, 0.1)
                )
            snap = gs.snapshot()
            self.assertEqual(snap["telemetry"]["distance_mm"], 0xFFFF)
            self.assertIsNone(snap["history"]["dist"][-1])
        finally:
            gs.close()

    # ------------------------------------------------------------------ Prop-3
    def test_prop03_log_seq_concurrent_monotonicity_and_bounded_ring(self) -> None:
        gs = GroundStation(poll_interval_s=0.05)
        try:
            seqs_seen: list[int] = []
            stop_obs = threading.Event()

            def _writer(tid: int) -> None:
                for i in range(80):
                    gs.log("SYS", f"t{tid}-{i}")

            def _observer() -> None:
                while not stop_obs.is_set():
                    s = gs.snapshot()
                    seqs_seen.append(s["log_seq"])
                    self.assertLessEqual(len(s["logs"]), 200)
                    # 日志条内 seq 严格单调递增
                    lseqs = [x["seq"] for x in s["logs"]]
                    self.assertEqual(lseqs, sorted(lseqs))

            obs = threading.Thread(target=_observer, daemon=True)
            obs.start()
            writers = [threading.Thread(target=_writer, args=(k,)) for k in range(5)]
            for w in writers:
                w.start()
            for w in writers:
                w.join()
            stop_obs.set()
            obs.join(timeout=1.0)

            self.assertEqual(seqs_seen, sorted(seqs_seen))
            final = gs.snapshot()
            self.assertEqual(final["log_seq"], 400)
            self.assertEqual(len(final["logs"]), 200)
            self.assertEqual(final["logs"][-1]["seq"], 400)
        finally:
            gs.close()

    # ------------------------------------------------------------------ Prop-4
    def test_prop04_ui_control_matrix_cartesian_safety_lattice(self) -> None:
        # 遍历 断连 / OwnerVision / 行进中 / Failsafe / CAP_OFFBOARD=0 / 遥测超时 笛卡尔积安全格
        for connected, is_udp, owner, mode, armed, failsafe, pwm, speed, off_cap, age in itertools.product(
            (False, True),
            (False, True),
            ("pc", "vision"),
            (0, 3),
            (False, True),
            (False, True),
            (0, 20),
            (0, 50),
            (0, proto.CAP_OFFBOARD),
            (0.05, 3.0),
        ):
            fw_caps = (AKEMAN_CAPS & ~proto.CAP_OFFBOARD) | off_cap
            snap = {
                "connected": connected,
                "is_udp": is_udp,
                "uart_drive": connected and mode == 3 and armed and not failsafe,
                "telemetry_age_s": age,
                "fw_caps": fw_caps,
                "cmd_throttle": 0,
                "cmd_turn": 0,
                "cmd_wheel_l": 0,
                "cmd_wheel_r": 0,
                "autotune": {"running": False},
                "agent": (
                    {"owner": owner, "has_vision": True, "has_detector": True, "vision_mode": "track" if owner == "vision" else "detect"}
                    if is_udp
                    else None
                ),
                "telemetry": {
                    "mode": mode,
                    "mode_name": "Offboard" if mode == 3 else "RC",
                    "armed": armed,
                    "failsafe": failsafe,
                    "has_ext": True,
                    "flags2": proto.FLAG2_STEER_ACKERMANN | proto.FLAG2_HAS_GIMBAL_YAW,
                    "pwm_l": pwm,
                    "pwm_r": 0,
                    "speed_l": speed,
                    "speed_r": 0,
                },
            }
            m = ui_control_matrix(snap)
            lvl, txt, drive_ok, write_ok = permission_state(snap)
            vis_owned = connected and is_udp and owner == "vision"

            if not connected:
                self.assertFalse(m["drive_controls"][0])  # CE-6
                self.assertFalse(m["stop"][0])
                self.assertFalse(m["offboard_arm"][0])
                self.assertFalse(drive_ok)
                self.assertFalse(write_ok)
            if vis_owned:
                self.assertFalse(m["drive_controls"][0])
                self.assertFalse(m["tune"][0])
                self.assertFalse(m["steer_switch"][0])
                self.assertTrue(m["stop"][0])
                self.assertTrue(m["disarm"][0])
                self.assertFalse(write_ok)
            if connected and armed and (pwm != 0 or speed != 0 or age > 1.5):
                self.assertFalse(m["steer_switch"][0])  # CE-5
            if failsafe:
                self.assertFalse(drive_ok)
                if connected and not vis_owned and off_cap == 0:
                    self.assertIn("CAP_OFFBOARD=0", txt)
            if connected and age > 1.5 and mode == 3 and armed and not failsafe and not vis_owned:
                self.assertFalse(drive_ok)
                self.assertEqual(lvl, "warn")

        # vision_ui_state 缺省 connected 默认 False
        self.assertFalse(vision_ui_state({"is_udp": True, "agent": {"owner": "vision"}})["vision_owned"])

    # ------------------------------------------------------------------ Prop-5
    def test_prop05_agent_rsp_error_does_not_clear_uart_drive(self) -> None:
        gs = GroundStation(poll_interval_s=0.05)
        try:
            gs.client = mock.MagicMock()
            gs.client.connected = True
            gs.client.is_udp = True
            gs.client.latest_agent_state.return_value = {"owner": "pc", "vision_mode": "detect"}
            gs.client.stats.return_value = (1, 1, 0)
            gs.client.send.return_value = 1
            gs.client.drain.return_value = [
                FrameEvent("err", {"error": "Agent: invalid param", "agent_rsp": True}, time.time())
            ]
            self.assertTrue(gs.enter_link_and_arm())
            self.assertTrue(gs.snapshot()["uart_drive"])
            gs._drain_serial()
            snap = gs.snapshot()
            self.assertTrue(snap["uart_drive"])
            self.assertIsNotNone(snap["last_cmd_reject"])
        finally:
            gs.close()

    # ------------------------------------------------------------------ Prop-6
    def test_prop06_parse_endpoint_bounds_and_disconnect_estop_full_zero(self) -> None:
        for bad in ("udp://127.0.0.1:0", "udp://127.0.0.1:65536", "udp://127.0.0.1:-1", "udp://:9000", ""):
            with self.assertRaises(ValueError, msg=bad):
                parse_endpoint(bad)
        for port in (1, 80, 9000, 65535):
            kind, addr = parse_endpoint(f"udp://10.0.0.1:{port}")
            self.assertEqual((kind, addr), ("udp", f"10.0.0.1:{port}"))

        # disconnect / emergency_stop 全字段归零
        for action in ("estop", "disconnect"):
            gs = GroundStation(poll_interval_s=0.05)
            demo = DemoCarClient(car="akeman", with_vision=False, auto_loop=False)
            gs.client = demo
            gs.connect_serial("demo://akeman", 115200)
            try:
                self.assertTrue(gs.enter_link_and_arm())
                gs.set_drive_target(40, -25)
                if action == "estop":
                    gs.emergency_stop()
                else:
                    gs.disconnect()
                snap = gs.snapshot()
                self.assertFalse(snap["uart_drive"])
                self.assertFalse(snap["wheel_mode"])
                self.assertEqual(
                    (snap["cmd_throttle"], snap["cmd_turn"], snap["cmd_wheel_l"], snap["cmd_wheel_r"]),
                    (0, 0, 0, 0),
                )
            finally:
                gs.close()

    # ------------------------------------------------------------------ Prop-7
    def test_prop07_autotune_numerical_guards_slew_bounds_and_fast_cancel(self) -> None:
        # CE-7: NaN / Inf / 非单调 / 0-gain / 长度不匹配
        with self.assertRaises(ValueError):
            autotune.identify_fopdt([0.1, 0.2, 0.3, 0.4, 0.5], [10.0, float("nan"), 30.0, 40.0, 40.0], 50.0)
        with self.assertRaises(ValueError):
            autotune.identify_fopdt([0.1, 0.3, 0.2, 0.4, 0.5], [10.0, 20.0, 30.0, 40.0, 40.0], 50.0)
        with self.assertRaises(ValueError):
            autotune.synthesize_imc_pid(autotune.FOPDTModel(0.0, 0.2, 0.05, 100.0, 200))
        with self.assertRaises(ValueError):
            autotune.synthesize_imc_pid(autotune.FOPDTModel(float("nan"), 0.2, 0.05, 100.0, 200))

        # evaluate_step 对 NaN / 非单调 / 长度不等返回惩罚代价且不产生负 IAE 或 NaN
        for bad_t, bad_y, sp in (
            ([0.1, 0.2], [10.0], 50.0),
            ([0.2, 0.1], [10.0, 20.0], 50.0),
            ([0.1, 0.2], [10.0, float("nan")], 50.0),
            ([0.1, 0.2], [10.0, 20.0], float("inf")),
        ):
            m = autotune.evaluate_step(bad_t, bad_y, sp, 100, 50, 0)
            self.assertGreaterEqual(m.iae, 0.0)
            self.assertTrue(math.isfinite(m.cost))
            self.assertEqual(m.cost, 1e9)

        # 仿真 PWM 范围与 SlewLimit 步进不变量
        plant = autotune.SimulatedPlant(max_pulses_l=320.0, max_pulses_r=310.0)
        t, yl, yr, stalled = plant.run_closed_loop_step(320, 310, 200, 60, 0, 50, 1.5)
        self.assertFalse(stalled)
        self.assertTrue(all(math.isfinite(x) and x >= 0.0 for x in yl + yr))
        self.assertGreater(len(t), 5)

        # 快速取消
        cancel = threading.Event()
        cancel.set()
        vc = _FakeClock()
        ht = autotune.HardwareTarget("/dev/null", cancel_event=cancel, clock=vc.now, sleep=vc.sleep)
        with self.assertRaises(InterruptedError):
            ht.connect()

    # ------------------------------------------------------------------ Prop-8
    def test_prop08_filter_keypoints_adversarial_inputs_never_crash(self) -> None:
        rng = random.Random(202608)
        adversarial = [
            None,
            [],
            "bad",
            123,
            [[float("nan"), float("inf"), 1.0]] * 5,
            [{"x": -50, "y": 9999, "conf": 0.9}] * 5,
            [[None, "abc", None], [10, 20]],
            [[rng.uniform(-500, 1500), rng.uniform(-500, 1500), rng.uniform(-1, 2)] for _ in range(17)],
            [[10, 20, 0.9]] * 11,  # 非法长度（既非 5 也非 17）
        ]
        for kps in adversarial:
            kind, pts = filter_keypoints(kps, 640, 480)
            self.assertIn(kind, ("", "face5", "coco17"))
            self.assertIn(len(pts), (0, 5, 17))
            for pt in pts:
                if pt is not None:
                    x, y, c = pt
                    self.assertTrue(math.isfinite(x) and math.isfinite(y) and math.isfinite(c))
                    self.assertGreaterEqual(x, 0.0)
                    self.assertLessEqual(x, 640.0)
                    self.assertGreaterEqual(y, 0.0)
                    self.assertLessEqual(y, 480.0)

    # ------------------------------------------------------------------ Prop-9
    def test_prop09_offboard_arm_grace_period_state_machine(self) -> None:
        gs = GroundStation(poll_interval_s=0.05)
        try:
            gs.client = mock.MagicMock()
            gs.client.connected = True
            gs.client.is_udp = False
            gs.client.latest_agent_state.return_value = None
            gs.client.stats.return_value = (1, 1, 0)
            gs.client.send.return_value = 1
            old_rc_tel = proto.encode_telemetry_payload(proto.MODE_RC, 0, 0, 0, 1000, 0, 0, 0, 0, 0)
            ev = FrameEvent(
                "rx",
                {"type": proto.TYPE_EVT, "dev": proto.DEV_SYSTEM, "cmd": proto.EVT_TELEMETRY, "seq": 1, "payload": old_rc_tel},
                time.time(),
            )
            self.assertTrue(gs.enter_link_and_arm())
            # 宽限期内（<=1.0s）到达的旧 RC 遥测不得误关 uart_drive
            gs.client.drain.return_value = [ev]
            gs._drain_serial()
            self.assertTrue(gs.snapshot()["uart_drive"])

            # 宽限期外（>1.0s）仍为 RC 遥测则必须自动关闭 uart_drive
            with gs._lock:
                gs._drive_enabled_at = time.monotonic() - 1.5
            gs.client.drain.return_value = [ev]
            gs._drain_serial()
            self.assertFalse(gs.snapshot()["uart_drive"])
        finally:
            gs.close()

    # ------------------------------------------------------------------ Prop-10
    def test_prop10_ui_keys_focus_page_switch_zero_residual_drive(self) -> None:
        # 验证 dashboard_qt 键盘/切页/失焦/急停核心状态机不变量（无 Qt 依赖时校验源码结构与纯模型，有 Qt 时直接跑方法）
        try:
            import dashboard_qt as dqt
            has_qt = True
        except (ImportError, SystemExit):
            has_qt = False

        if has_qt:
            class _DummyPad:
                def __init__(self) -> None:
                    self.hold = True
                    self.ext = (10, 20)

                def set_external(self, trn: int, thr: int) -> None:
                    self.ext = (trn, thr)

                def recenter(self, notify: bool = True) -> None:
                    self.ext = (0, 0)

            class _DummyStack:
                def __init__(self) -> None:
                    self.idx = 0

                def currentIndex(self) -> int:
                    return self.idx

                def setCurrentIndex(self, idx: int) -> None:
                    self.idx = idx

            class _FakeWin:
                _clear_keys = dqt.MainWindow._clear_keys
                _set_drive_page = dqt.MainWindow._set_drive_page
                _reset_drive_ui = dqt.MainWindow._reset_drive_ui

                def __init__(self) -> None:
                    self._keys = {"fwd", "left"}
                    self._pending = {"drive": lambda: None, "gimbal": lambda: None}
                    self.pad = _DummyPad()
                    self.stack_drive = _DummyStack()
                    self.chk_hold = object()
                    self.lbl_out = mock.MagicMock()
                    self.applied: list[tuple[int, int, bool]] = []
                    self.wheels_zeroed = 0

                def _apply_drive(self, trn: int, thr: int, immediate: bool = False) -> None:
                    self.applied.append((trn, thr, immediate))

                def _zero_wheels(self, send: bool = True) -> None:
                    self.wheels_zeroed += 1

                def _set_silent(self, w, val, checked: bool = False) -> None:
                    pass

            win = _FakeWin()
            win._set_drive_page(1)
            self.assertEqual(win._keys, set())
            self.assertEqual(win.pad.ext, (0, 0))
            self.assertIn((0, 0, True), win.applied)

            win._pending = {"drive": lambda: None, "gimbal": lambda: None, "sonar": lambda: None}
            win._keys = {"back"}
            win._reset_drive_ui()
            self.assertEqual(win._pending, {})
            self.assertEqual(win._keys, set())
            self.assertFalse(win.pad.hold)
        else:
            # 无 PySide6/PyQt5 环境：静态校验关键不变量函数体与调用顺序，确保零回归
            import ast
            tree = ast.parse((_THIS_DIR / "dashboard_qt.py").read_text(encoding="utf-8"))
            methods = {}
            for node in ast.walk(tree):
                if isinstance(node, ast.FunctionDef):
                    methods[node.name] = ast.unparse(node)
            # _set_drive_page 必须先 _clear_keys() 再 setCurrentIndex
            sdp = methods["_set_drive_page"]
            self.assertLess(sdp.index("_clear_keys"), sdp.index("setCurrentIndex"))
            # _reset_drive_ui 必须清空全部 _pending
            self.assertIn("_pending.clear()", methods["_reset_drive_ui"])
            # WindowDeactivate 必须调用 _clear_keys()
            self.assertIn("_clear_keys()", methods["eventFilter"])
            # _on_disarm 与 _on_stop 必须走 urgent=True
            self.assertIn("urgent=True", methods["_on_disarm"])
            self.assertIn("urgent=True", methods["_on_stop"])

    # ------------------------------------------------------------------ Prop-11
    def test_prop11_voice_safety_gates_failsafe_budget_nan_and_isolation(self) -> None:
        val = SafetyValidator()
        base_snap = {
            "connected": True,
            "is_udp": True,
            "fw_caps": AKEMAN_CAPS,
            "uart_drive": True,
            "level": 40,
            "sonar_angle": 90,
            "agent": {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"},
            "telemetry": {
                "mode": proto.MODE_OFFBOARD, "armed": True, "failsafe": False, "obstacle": False,
                "imu_ok": True, "has_ext": True, "flags2": proto.FLAG2_HAS_GIMBAL_YAW,
                "pwm_l": 0, "pwm_r": 0, "speed_l": 0, "speed_r": 0, "pitch_deg": 65, "gimbal_yaw_deg": 90,
            },
        }
        fs_snap = json.loads(json.dumps(base_snap))
        fs_snap["uart_drive"] = False
        fs_snap["telemetry"]["armed"] = False
        fs_snap["telemetry"]["failsafe"] = True

        # CE-2: Failsafe 拦截 vision:track 与 mode:auto_line/auto_avoid
        for step, txt in (
            ({"op": "vision", "vision_mode": "track"}, "开启视觉追踪"),
            ({"op": "mode", "chassis_mode": "auto_line"}, "切到自动循迹"),
            ({"op": "mode", "chassis_mode": "auto_avoid"}, "切到自动避障"),
        ):
            ok, _, _, _ = val.validate(VoicePlan(ok=True, steps=[step]), fs_snap, raw_text=txt, auto_arm=True)
            self.assertFalse(ok, f"CE-2 failed to block {step}")
            self.assertIsNotNone(check_pre_llm_gate(txt, fs_snap, auto_arm=True))

        # CE-3: 5×360° 旋转必须被累计运动预算拦截
        plan_5x360 = VoicePlan(ok=True, steps=[{"op": "rotate", "left_deg": 360}] * 5)
        ok_rot, _, reason_rot, _ = val.validate(plan_5x360, base_snap, raw_text="原地左转五圈")
        self.assertFalse(ok_rot)
        self.assertIn("超过上限", reason_rot)

        # CE-4: LLM 返回 NaN / Infinity 必须拒绝
        planner = OllamaPlanner()
        for bad_json in ('{"ok":true,"steps":[{"op":"drive","throttle":30,"duration_s":NaN}]}',
                         '{"ok":true,"steps":[{"op":"drive","throttle":30,"duration_s":Infinity}]}'):
            with mock.patch.object(planner, "_post_chat", return_value={"message": {"content": bad_json}}):
                p = planner.plan("前进")
                self.assertFalse(p.ok)

        # CE-9: state_gate 拦截未归一化中文数字“左转九十度”（无 IMU 时必须 0ms 拦住）
        no_imu = json.loads(json.dumps(base_snap))
        no_imu["fw_caps"] = AKEMAN_CAPS & ~proto.CAP_IMU
        self.assertIsNotNone(check_pre_llm_gate("左转九十度", no_imu))

        # CE-10: “底盘不动，云台抬头20度”不得误判为底盘运动，且禁止 LLM 偷加 drive
        self.assertIsNone(check_pre_llm_gate("底盘不动，云台抬头20度", fs_snap))
        ok_g, steps_g, _, _ = val.validate(
            VoicePlan(ok=True, steps=[{"op": "gimbal", "up": 20}]),
            fs_snap,
            raw_text="底盘不动，云台抬头20度",
        )
        self.assertTrue(ok_g)
        self.assertEqual(steps_g[0]["op"], "gimbal")

        # 负云台微调拒绝 + “不要停车”不触发急停 + “停止追踪并停下”触发急停
        ok_neg_g, _, _, _ = val.validate(VoicePlan(ok=True, steps=[{"op": "gimbal", "up": -10}]), base_snap, raw_text="云台抬头")
        self.assertFalse(ok_neg_g)
        p_nostop = parse_rule_nlu("不要停车")
        self.assertIsNotNone(p_nostop)
        self.assertFalse(p_nostop.ok)
        p_tstop = parse_rule_nlu("停止追踪并停下")
        self.assertIsNotNone(p_tstop)
        self.assertTrue(p_tstop.ok)
        self.assertEqual(p_tstop.steps, [{"op": "stop"}])

        # VoiceLimits 边界校验
        with self.assertRaises(ValueError):
            VoiceLimits(max_forward_throttle=-5)
        with self.assertRaises(ValueError):
            VoiceLimits(min_duration_s=5.0, max_duration_s=1.0)
        with self.assertRaises(ValueError):
            VoiceLimits(yaw_left_sign=2)

        # ShortTermContext “继续走”保留倒车方向
        ctx = ShortTermContext()
        ctx.record_execution([{"op": "drive", "throttle": -25, "turn": 0, "duration_s": 1.0}], snap=base_snap)
        p_cont = ctx.resolve("继续走", snap=base_snap)
        self.assertIsNotNone(p_cont)
        self.assertLess(p_cont.steps[0]["throttle"], 0)

    # ------------------------------------------------------------------ Prop-12
    def test_prop12_dry_run_zero_tx_and_yaw_sign_and_nan_abort(self) -> None:
        gs = GroundStation(poll_interval_s=0.05)
        demo = DemoCarClient(car="akeman", with_vision=True, auto_loop=False)
        gs.client = demo
        gs.connect_serial("demo://akeman", 115200)
        gs._drain_serial()
        try:
            tx_before = gs.snapshot()["stats"]["tx"]
            ctrl = VoiceController(gs, mock.MagicMock(), auto_arm=True, dry_run=True)
            for cmd in ("往前走两秒", "原地左转30度", "云台抬头15度", "声呐看左边"):
                res = ctrl.execute_text(cmd)
                self.assertTrue(res.ok, f"{cmd}: {res.reply}")
            self.assertEqual(gs.snapshot()["stats"]["tx"], tx_before)
        finally:
            gs.close()

        # NaN yaw 与 yaw_left_sign 反号必中止
        vc = _FakeClock()

        class _NanGS:
            def __init__(self, yaw_val: float) -> None:
                self.yaw_val = yaw_val
                self.rx = 1
                self.last_turn = 0

            def set_drive_target(self, _thr: int, trn: int) -> None:
                self.last_turn = trn
                if math.isfinite(self.yaw_val) and trn != 0:
                    # 故意与 yaw_left_sign=+1 反向变化
                    self.yaw_val += (15.0 if trn < 0 else -15.0) * -1.0

            def snapshot(self):
                self.rx += 1
                return {
                    "connected": True, "is_udp": False, "agent": None,
                    "fw_caps": AKEMAN_CAPS, "uart_drive": True,
                    "telemetry_rx_count": self.rx, "telemetry_age_s": 0.02,
                    "telemetry": {"mode": proto.MODE_OFFBOARD, "armed": True, "failsafe": False, "imu_ok": True, "yaw_deg": self.yaw_val},
                }

        ex_nan = StepExecutor(_NanGS(float("nan")), slice_s=0.02, clock=vc.now, sleep=vc.sleep)
        r_nan = ex_nan.execute_steps([{"op": "rotate", "left_deg": 20}])
        self.assertFalse(r_nan.ok)
        self.assertIn("NaN", r_nan.reply)

        gs_rev = _NanGS(0.0)
        ex_rev = StepExecutor(gs_rev, limits=VoiceLimits(yaw_left_sign=1), slice_s=0.02, clock=vc.now, sleep=vc.sleep)
        r_rev = ex_rev.execute_steps([{"op": "rotate", "left_deg": 30}])
        self.assertFalse(r_rev.ok)
        self.assertIn("--yaw-left-sign", r_rev.reply)
        self.assertEqual(gs_rev.last_turn, 0)

    # ------------------------------------------------------------------ Prop-13
    def test_prop13_relay_reassembler_out_of_order_dups_and_bounded_slots(self) -> None:
        rng = random.Random(202613)
        reasm = relay.Reassembler(max_slots=4, timeout_s=0.25)
        t = 10.0
        for fid in range(1, 30):
            payload = bytes(rng.randint(0, 255) for _ in range(rng.randint(1, 3500)))
            chunks = relay.split_chunks(relay.CHAN_MEDIA_FRAME, fid, payload)
            # 乱序 + 重复发送分片
            order = list(chunks) + ([chunks[0]] if chunks else [])
            rng.shuffle(order)
            out = None
            for raw in order:
                pkt = relay.decode_chunk(raw)
                self.assertIsNotNone(pkt)
                res = reasm.feed(pkt, t)
                if res is not None:
                    out = res
            self.assertEqual(out, payload)
            self.assertLessEqual(len(reasm._slots), 4)
            t += 0.01

        # 注入 20 个未完成帧，槽位永远 <= max_slots
        for fid in range(100, 120):
            big = b"A" * 3000
            first_pkt = relay.decode_chunk(relay.split_chunks(relay.CHAN_MEDIA_FRAME, fid, big)[0])
            self.assertIsNone(reasm.feed(first_pkt, t))
            self.assertLessEqual(len(reasm._slots), 4)

    # ------------------------------------------------------------------ Prop-14
    def test_prop14_audio_gate_rejects_dc_offset_and_single_spike(self) -> None:
        gate = AudioGate()
        sr = 16000
        n = int(sr * 0.30)  # 0.30s >= 0.20s

        # CE-8a: 纯直流偏置（绝对幅度很高但交流能量为 0）必拒
        dc_pcm = struct.pack(f"<{n}h", *([8000] * n))
        ok_dc, msg_dc, _ = gate.check(dc_pcm, sample_rate=sr)
        self.assertFalse(ok_dc)
        self.assertIn("未检测到有效人声", msg_dc)

        # CE-8b: 单点毛刺（Peak=0.122 >> 0.015 但 RMS=0.00176 < 0.004）必拒
        spike = [0] * n
        spike[n // 2] = 4000
        ok_sp, msg_sp, _ = gate.check(struct.pack(f"<{n}h", *spike), sample_rate=sr)
        self.assertFalse(ok_sp)
        self.assertIn("未检测到有效人声", msg_sp)

        # 独立配置 min_peak 时，min_rms=0 不得关闭 min_peak
        gate_peak_only = AudioGate(min_rms=0.0, min_peak=0.05)
        quiet = struct.pack(f"<{n}h", *([100, -100] * (n // 2)))
        ok_q, _, _ = gate_peak_only.check(quiet, sample_rate=sr)
        self.assertFalse(ok_q)


if __name__ == "__main__":
    unittest.main()
