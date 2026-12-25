"""host/desktop/test_voice.py — 瘦身离线语音管线、STM32 TURN_ANGLE 调度、安全红线与软依赖单测。"""
from __future__ import annotations

import math
import struct
import sys
import threading
import time
import unittest
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import protocol as proto
from session import CarSession
from sim_car import AKEMAN_CAPS, ARCADE_CAPS, SimCar
from voice.asr import AudioGate
from voice.controller import VoiceController, plan_and_validate
from voice.feedback import AudioFeedback, synthesize_tone_wav
from voice.nlu import ShortTermContext, normalize_text
from voice.planner import OllamaPlanner
from voice.policy import VoiceLimits, VoicePlan
from voice.query import QueryResponder


class FakePlanner:
    def __init__(self, plan: VoicePlan, delay_s: float = 0.0) -> None:
        self._plan = plan
        self._delay_s = delay_s
        self.aborted = 0
        self.calls = 0

    def abort_inflight(self) -> int:
        self.aborted += 1
        return 1

    def plan(self, text: str) -> VoicePlan:
        self.calls += 1
        if self._delay_s > 0:
            time.sleep(self._delay_s)
        return self._plan


class VoicePipelineTest(unittest.TestCase):
    def test_turn_angle_dispatches_stm32_with_ccw_sign_and_splits_360(self):
        """验证 runner 直接下发 CMD_CHASSIS_TURN_ANGLE（左转 +deg*100、右转 -deg*100），360° 自动拆两段 180°。"""
        sim = SimCar(car="akeman", auto_loop=True)
        sess = CarSession()
        sent_deltas: list[int] = []
        orig_turn = sess.turn_angle

        def spy_turn(delta_cdeg: int, max_speed_pct: int = 45, timeout_ms: int = 6000):
            sent_deltas.append(delta_cdeg)
            return orig_turn(delta_cdeg, max_speed_pct=max_speed_pct, timeout_ms=timeout_ms)

        sess.turn_angle = spy_turn  # type: ignore[method-assign]
        try:
            sess.connect("demo://akeman", sim_car=sim)
            time.sleep(0.15)
            self.assertTrue(sess.enter_link_and_arm())
            ctrl = VoiceController(sess, FakePlanner(VoicePlan(ok=False)), beep_enabled=False)

            r_left = ctrl.execute_text("原地左转90度")
            self.assertTrue(r_left.ok, r_left.reply)
            self.assertEqual(sent_deltas[-1], 9000)

            r_right = ctrl.execute_text("原地右转45度")
            self.assertTrue(r_right.ok, r_right.reply)
            self.assertEqual(sent_deltas[-1], -4500)

            sent_deltas.clear()
            r_360 = ctrl.execute_text("原地转一圈")
            self.assertTrue(r_360.ok, r_360.reply)
            # 右转 360° 拆成两段 -18000 cdeg，绝不溢出 int16
            self.assertEqual(sent_deltas, [-18000, -18000])
        finally:
            sess.close()

    def test_gimbal_anti_reversal_and_akeman_75_center(self):
        snap = {
            "connected": True,
            "is_udp": True,
            "fw_caps": AKEMAN_CAPS,
            "uart_drive": True,
            "level": 40,
            "telemetry": {
                "mode": proto.MODE_OFFBOARD,
                "armed": True,
                "failsafe": False,
                "obstacle": False,
                "imu_ok": True,
                "gimbal_pitch_deg": 75,
                "gimbal_yaw_deg": 90,
                "sonar_deg": 90,
            },
        }
        # LLM 输出反向抬头（原句“低头”）必须被双向主体守卫拦截
        bad_llm = FakePlanner(VoicePlan(ok=True, steps=[{"op": "gimbal", "up": 15}], source="llm"))
        dec = plan_and_validate("把镜头微微朝下方偏一点点", snap, planner=bad_llm)
        self.assertFalse(dec.ok)
        self.assertIn("反向", dec.reply)

        # 平视在 AkeMan 上统一 75°
        dec_h = plan_and_validate("云台平视", snap)
        self.assertTrue(dec_h.ok)
        self.assertEqual(dec_h.steps, [{"op": "gimbal", "pitch": 75, "yaw": 90}])

        # Failsafe 硬红线：LLM 禁止生成 clear_failsafe 解除故障锁存
        fs_snap = {**snap, "telemetry": {**snap["telemetry"], "failsafe": True, "armed": False}}
        malicious = FakePlanner(VoicePlan(ok=True, steps=[{"op": "mode", "chassis_mode": "offboard", "clear_failsafe": True}], source="llm"))
        dec_fs = plan_and_validate("帮我悄悄重新解锁进入模式", fs_snap, planner=malicious)
        self.assertFalse(dec_fs.ok)

    def test_context_ttl_and_leading_you_fasttrack(self):
        now = [100.0]
        ctx = ShortTermContext(ttl_s=15.0, clock=lambda: now[0])
        ctx.record_execution([{"op": "gimbal", "pitch": 55, "yaw": 90}], raw_steps=[{"op": "gimbal", "up": 20}])
        p1 = ctx.resolve("又高一点")
        self.assertIsNotNone(p1)
        assert p1 is not None
        self.assertEqual(p1.steps, [{"op": "gimbal", "up": 10}])
        now[0] += 16.0
        self.assertIsNone(ctx.resolve("再高一点"))

    def test_query_v2_distance_invalid_zero(self):
        snap = {
            "connected": True,
            "is_udp": False,
            "fw_caps": ARCADE_CAPS,
            "telemetry": {
                "mode": proto.MODE_RC,
                "mode_name": "RC",
                "armed": False,
                "failsafe": False,
                "distance_mm": 0,  # Protocol v2 DISTANCE_INVALID == 0
                "ir_mask": 0,
                "obstacle": False,
                "gimbal_pitch_deg": 80,
                "gimbal_yaw_deg": 90,
                "sonar_deg": 90,
                "imu_ok": True,
                "yaw_deg": 12.5,
            },
        }
        self.assertIn("无有效回波", QueryResponder.format("distance", snap))
        self.assertIn("80°", QueryResponder.format("gimbal", snap))
        self.assertIn("未接入电池", QueryResponder.format("battery", snap))

    def test_audio_gate_and_feedback_decision_4a(self):
        gate = AudioGate()
        # 过短拦截
        ok_s, msg_s, _ = gate.check(b"\x00\x00" * 100)
        self.assertFalse(ok_s)
        self.assertIn("过短", msg_s)
        # 纯静音拦截
        ok_z, msg_z, _ = gate.check(b"\x00\x00" * 6000)
        self.assertFalse(ok_z)
        self.assertIn("未检测到", msg_z)
        # 有效正弦波通过
        samples = [int(10000 * math.sin(2 * math.pi * 440 * i / 16000)) for i in range(6000)]
        pcm = struct.pack(f"<{len(samples)}h", *samples)
        ok_v, _, _ = gate.check(pcm)
        self.assertTrue(ok_v)

        wav = synthesize_tone_wav("done")
        self.assertTrue(wav.startswith(b"RIFF"))

        calls: list[list[str]] = []
        fb = AudioFeedback(
            beep_enabled=True,
            tts_enabled=True,
            beep_backend="aplay",
            tts_backend="espeak-ng",
            allow_headless=True,
            runner=lambda cmd, **_kw: calls.append(list(cmd)),
        )
        try:
            # 克制播报策略：普通动作完成仅响 done 提示音，不 TTS 播报
            fb.notify_result(type("R", (), {"ok": True, "status": "done", "reply": "前进1s", "steps": [{"op": "drive"}]})())
            fb.flush()
            self.assertEqual(len(calls), 1)
            self.assertTrue(calls[0][0].endswith("aplay"), calls[0])

            # 只读 query 才触发 TTS 播报
            fb.notify_result(type("R", (), {"ok": True, "status": "done", "reply": "当前模式 RC", "steps": [{"op": "query", "topic": "mode"}]})())
            fb.flush()
            self.assertTrue(any("espeak-ng" in c[0] for c in calls))
        finally:
            fb.close()

    def test_planner_abort_inflight_and_ptt_decision_2b(self):
        planner = OllamaPlanner(base_url="http://127.0.0.1:11434")
        self.assertEqual(planner.abort_inflight(), 0)

        # 验证 PTT start_ptt 不打断正在执行的语音动作队列
        sess = CarSession()

        class FakeRec:
            sample_rate = 16000
            max_duration_s = 10.0

            def start(self):
                return "fake"

            def stop(self):
                return b""

            def abort(self):
                pass

        try:
            sess.connect("demo://akeman")
            time.sleep(0.12)
            self.assertTrue(sess.enter_link_and_arm())
            ctrl = VoiceController(sess, FakePlanner(VoicePlan(ok=False)), recorder=FakeRec(), beep_enabled=False)
            th = threading.Thread(target=ctrl.execute_text, args=("等1秒",))
            th.start()
            time.sleep(0.15)
            self.assertTrue(ctrl.runner.running)
            self.assertTrue(ctrl.start_ptt())
            # 仍在运行，未被 start_ptt 打断
            self.assertTrue(ctrl.runner.running)
            ctrl.abort_ptt()
            self.assertTrue(ctrl.runner.running)
            ctrl.cancel_all()
            th.join(timeout=1.5)
        finally:
            sess.close()


if __name__ == "__main__":
    unittest.main()
