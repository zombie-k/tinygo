"""host/desktop/test_voice_control.py — 语音/文本大模型控车引擎全量离线单测（0 网络、0 硬件、0 skipped）。"""

from __future__ import annotations

import io
import json
import math
import os
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
import wave
from pathlib import Path
from typing import Any, Dict, List, Optional
from unittest import mock

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import main as desktop_main  # noqa: E402
import protocol as proto  # noqa: E402
import voice_cli  # noqa: E402
from ground_station import GroundStation  # noqa: E402
from voice.asr import (  # noqa: E402
    ASRError,
    AudioGate,
    AudioGateError,
    DEFAULT_ASR_MODEL_DIR,
    ENV_ASR_MODEL_DIR,
    LocalASR,
    PTTRecorder,
    pcm16_to_float32,
    resolve_model_dir,
)
from voice.context import ShortTermContext  # noqa: E402
from voice.demo_client import AKEMAN_CAPS, ARCADE_CAPS, DemoCarClient  # noqa: E402
from voice.executor import ExecutionResult, QueryResponder, SafetyValidator, StepExecutor, VoiceController, wrap180  # noqa: E402
from voice.fastpath import match_fastpath  # noqa: E402
from voice.feedback import AudioFeedback, TONE_NAMES, synthesize_tone_wav  # noqa: E402
from voice.normalizer import normalize_text  # noqa: E402
from voice.planner import OllamaPlanner  # noqa: E402
from voice.rule_nlu import parse_rule_nlu  # noqa: E402
from voice.schema import (  # noqa: E402
    OLLAMA_JSON_SCHEMA,
    OP_DOMAIN,
    SUBJECT_REGISTRY,
    SYSTEM_PROMPT,
    VoiceLimits,
    VoicePlan,
    default_gimbal_center,
    format_steps_reply,
    is_failsafe_unlock_phrase,
    scale_voice_limits,
)
from voice.state_gate import check_pre_llm_gate  # noqa: E402


class _StubPlanner:
    """确定性离线 Planner，用于验证 VoiceController / SafetyValidator / StepExecutor 闭环。"""

    def __init__(self, responses: Dict[str, VoicePlan], delay_s: float = 0.0) -> None:
        self.responses = responses
        self.delay_s = delay_s
        self.calls: List[str] = []

    def plan(self, text: str, *, state: Optional[Dict[str, Any]] = None, jpeg: bytes = b"") -> VoicePlan:
        self.calls.append(text)
        if self.delay_s > 0:
            time.sleep(self.delay_s)
        return self.responses.get(text, VoicePlan(ok=False, steps=[], reason="未匹配桩指令"))


class _VClock:
    """确定性虚拟单调时钟，用于将耗时闭环/步进单测从真实墙钟提速至毫秒级。"""

    def __init__(self, start: float = 0.0, on_advance=None) -> None:
        self.t = float(start)
        self._on_advance = on_advance

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        step = max(0.0, float(dt))
        self.t += step
        if self._on_advance is not None and step > 0.0:
            self._on_advance(step)


def _make_demo_gs(car: str = "akeman", with_vision: bool = True) -> tuple[GroundStation, DemoCarClient]:
    gs = GroundStation(poll_interval_s=0.002)
    demo = DemoCarClient(car=car, with_vision=with_vision, tick_s=0.002)
    gs.client = demo
    gs.connect_serial(f"demo://{car}", 115200)
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        snap = gs.snapshot()
        if snap["telemetry_rx_count"] > 0 and snap["fw_caps"] is not None:
            break
        time.sleep(0.002)
    return gs, demo


def _wait_cond(pred, timeout_s: float = 1.5) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.002)
    return bool(pred())


def _plan(*steps: Dict[str, Any], source: str = "llm") -> VoicePlan:
    return VoicePlan(ok=True, steps=list(steps), source=source)


def _make_snap(**ov) -> Dict[str, Any]:
    snap: Dict[str, Any] = {
        "connected": True,
        "is_udp": True,
        "port": "udp://192.168.1.50:9000",
        "telemetry_age_s": 0.08,
        "telemetry_rx_count": 10,
        "fw_caps": AKEMAN_CAPS,
        "uart_drive": True,
        "cmd_throttle": 0,
        "cmd_turn": 0,
        "cmd_wheel_l": 0,
        "cmd_wheel_r": 0,
        "level": 40,
        "sonar_angle": 90,
        "closed_loop": True,
        "agent": {
            "ok": True,
            "owner": "pc",
            "has_vision": True,
            "has_detector": True,
            "vision_mode": "detect",
            "track_mode": "cascade",
        },
        "telemetry": {
            "mode": proto.MODE_OFFBOARD,
            "mode_name": "OFFBOARD",
            "armed": True,
            "failsafe": False,
            "failsafe_reason_name": "NONE",
            "obstacle": False,
            "distance_mm": 420,
            "ir_mask": 0,
            "imu_ok": True,
            "ps2_ok": False,
            "yaw_deg": 12.4,
            "speed_l": 0,
            "speed_r": 0,
            "closed_loop": True,
            "has_ext": True,
            "has_gimbal_yaw": True,
            "flags2": proto.FLAG2_HAS_GIMBAL_YAW | proto.FLAG2_STEER_ACKERMANN | proto.FLAG2_CLOSED_LOOP,
            "pwm_l": 0,
            "pwm_r": 0,
            "pitch_deg": 65,
            "gimbal_yaw_deg": 90,
            "sonar_deg": 90,
        },
    }
    for k, v in ov.items():
        if k in ("telemetry", "agent") and isinstance(v, dict):
            snap[k].update(v)
        else:
            snap[k] = v
    return snap


class FastPathTest(unittest.TestCase):
    def test_hard_and_soft_stop_words_hit_0ms(self) -> None:
        for text in ("停", "急停", "刹车", "别动", "站住", "快停", "停车", "停下来", "stop", "STOP!", "halt", "emergency stop"):
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertEqual(plan.source, "fastpath")
            self.assertEqual(plan.latency_ms, 0.0)
            self.assertEqual(plan.steps, [{"op": "stop"}])

    def test_disarm_and_stop_tracking_do_not_latch_stop(self) -> None:
        for text in ("别跟了", "撤防", "退出追踪", "停止追踪", "停止跟踪", "停止跟随", "解除武装", "disarm"):
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertEqual(plan.source, "fastpath")
            self.assertEqual(plan.steps, [{"op": "disarm"}])

    def test_normal_and_compound_vision_commands_bypass_fastpath(self) -> None:
        # V2 规则解析器：真正的自由口语/未知文本走 LLM，确定性单步与复合句走 0ms 规则，越界外设陷阱 0ms 拒答
        for free_text in (
            "desktop",
            "今天天气怎样",
            "让小车小心翼翼向前蹭一小段距离",
            "云台转到50度",
            "把摄像头稍微抬高一点看看天花板",
        ):
            self.assertIsNone(match_fastpath(free_text), free_text)

        # V2 0ms 确定性命中（单步、多步、句内主体继承）
        for text, expected in (
            ("慢慢往前走两秒", [{"op": "drive", "throttle": 25, "turn": 0, "duration_s": 2.0}]),
            ("云台抬头20度", [{"op": "gimbal", "up": 20}]),
            ("声呐看左边", [{"op": "sonar", "angle": 180}]),
            ("开启视觉追踪", [{"op": "vision", "vision_mode": "track"}]),
            ("别跟了，切到纯图传", [{"op": "disarm"}, {"op": "vision", "vision_mode": "stream"}]),
            ("切到级联追踪", [{"op": "vision", "vision_mode": "track", "track_mode": "cascade"}]),
            ("云台抬头20度再左转30度", [{"op": "gimbal", "up": 20, "left": 30}]),
            ("云台抬头20度再原地左转90度", [{"op": "gimbal", "up": 20}, {"op": "rotate", "left_deg": 90}]),
            ("别跟了，切纯图传再云台回中", [{"op": "disarm"}, {"op": "vision", "vision_mode": "stream"}, {"op": "center", "target": "gimbal"}]),
            ("原地转圈，然后往前走两秒", [{"op": "rotate", "right_deg": 360}, {"op": "drive", "throttle": 35, "turn": 0, "duration_s": 2.0}]),
            ("前进两秒再原地掉头", [{"op": "drive", "throttle": 35, "turn": 0, "duration_s": 2.0}, {"op": "rotate", "right_deg": 180}]),
            ("停两秒再往前走", [{"op": "wait", "duration_s": 2.0}, {"op": "drive", "throttle": 35, "turn": 0, "duration_s": 1.0}]),
            ("云台左转30度", [{"op": "gimbal", "left": 30}]),
            ("声呐右转45度", [{"op": "sonar", "delta": -45}]),
            ("镜头左偏15度", [{"op": "gimbal", "left": 15}]),
        ):
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertTrue(plan.ok, text)
            self.assertEqual(plan.source, "fastpath", text)
            self.assertEqual(plan.steps, expected, text)

        # 外设错用底盘动作/时长陷阱：0ms 明确拒答，绝不转到底盘
        for bad_periph in ("云台原地左转", "声呐转一圈", "镜头原地右转", "云台左转两秒"):
            plan = match_fastpath(bad_periph)
            self.assertIsNotNone(plan, bad_periph)
            self.assertFalse(plan.ok, bad_periph)
            self.assertEqual(plan.steps, [], bad_periph)

    def test_deterministic_mode_and_vision_fastpath_and_ambiguous_reject(self) -> None:
        cases = [
            ("模式切换视觉检测", [{"op": "vision", "vision_mode": "detect"}]),
            ("视觉检测", [{"op": "vision", "vision_mode": "detect"}]),
            ("仅检测", [{"op": "vision", "vision_mode": "detect"}]),
            ("模式切换视觉跟踪", [{"op": "vision", "vision_mode": "track"}]),
            ("视觉跟踪", [{"op": "vision", "vision_mode": "track"}]),
            ("视觉追踪", [{"op": "vision", "vision_mode": "track"}]),
            ("开启视觉跟踪", [{"op": "vision", "vision_mode": "track"}]),
            ("开始跟随", [{"op": "vision", "vision_mode": "track"}]),
            ("模式切换纯图传", [{"op": "vision", "vision_mode": "stream"}]),
            ("纯图传", [{"op": "vision", "vision_mode": "stream"}]),
            ("模式切换RC", [{"op": "mode", "chassis_mode": "rc"}]),
            ("切RC", [{"op": "mode", "chassis_mode": "rc"}]),
            ("切循迹", [{"op": "mode", "chassis_mode": "auto_line"}]),
            ("切自动循迹", [{"op": "mode", "chassis_mode": "auto_line"}]),
            ("切避障", [{"op": "mode", "chassis_mode": "auto_avoid"}]),
            ("切自动避障", [{"op": "mode", "chassis_mode": "auto_avoid"}]),
            ("切外部控制", [{"op": "mode", "chassis_mode": "offboard"}]),
            ("切offboard", [{"op": "mode", "chassis_mode": "offboard"}]),
        ]
        for text, expected in cases:
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertTrue(plan.ok, text)
            self.assertEqual(plan.source, "fastpath", text)
            self.assertEqual(plan.latency_ms, 0.0, text)
            self.assertEqual(plan.steps, expected, text)

        for amb in ("模式切换视觉", "切换视觉", "切视觉", "切换模式"):
            plan = match_fastpath(amb)
            self.assertIsNotNone(plan, amb)
            self.assertFalse(plan.ok, amb)
            self.assertEqual(plan.source, "fastpath", amb)
            self.assertEqual(plan.steps, [], amb)
            self.assertIn("视觉检测", plan.reason, amb)

    def test_deterministic_spot_turn_fastpath_and_custom_limits(self) -> None:
        # 1. 原地转圈/转一圈 -> 360° 闭环 rotate；原地调头/掉头 -> 180° 闭环 rotate
        for text, expected in (
            ("原地转圈", [{"op": "rotate", "right_deg": 360}]),
            ("转圈", [{"op": "rotate", "right_deg": 360}]),
            ("原地转一圈", [{"op": "rotate", "right_deg": 360}]),
            ("转一圈", [{"op": "rotate", "right_deg": 360}]),
            ("原地旋转", [{"op": "rotate", "right_deg": 360}]),
            ("原地左转圈", [{"op": "rotate", "left_deg": 360}]),
            ("原地调头", [{"op": "rotate", "right_deg": 180}]),
            ("原地掉头", [{"op": "rotate", "right_deg": 180}]),
            ("调头", [{"op": "rotate", "right_deg": 180}]),
            ("掉头", [{"op": "rotate", "right_deg": 180}]),
            ("转身", [{"op": "rotate", "right_deg": 180}]),
            ("向后转", [{"op": "rotate", "right_deg": 180}]),
            ("原地左调头", [{"op": "rotate", "left_deg": 180}]),
        ):
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertTrue(plan.ok, text)
            self.assertEqual(plan.source, "fastpath", text)
            self.assertEqual(plan.latency_ms, 0.0, text)
            self.assertEqual(plan.steps, expected, text)

        # 2. 定角旋转短句（阿拉伯数字 + 中文数字 + 转/旋/偏 + 度/°）
        deg_cases = [
            ("原地左转10度", {"op": "rotate", "left_deg": 10}),
            ("原地左转 10 度", {"op": "rotate", "left_deg": 10}),
            ("右转30度", {"op": "rotate", "right_deg": 30}),
            ("原地左转90度", {"op": "rotate", "left_deg": 90}),
            ("左偏15°", {"op": "rotate", "left_deg": 15}),
            ("原地右旋45度", {"op": "rotate", "right_deg": 45}),
            ("向左转60度", {"op": "rotate", "left_deg": 60}),
            ("小车右转20度", {"op": "rotate", "right_deg": 20}),
            ("原地左转十度", {"op": "rotate", "left_deg": 10}),
            ("右转三十度", {"op": "rotate", "right_deg": 30}),
            ("原地左转四十五度", {"op": "rotate", "left_deg": 45}),
            ("右转九十度", {"op": "rotate", "right_deg": 90}),
            ("左转一百零五度", {"op": "rotate", "left_deg": 105}),
            ("右转一百八度", {"op": "rotate", "right_deg": 180}),
            ("原地左转一百八十度", {"op": "rotate", "left_deg": 180}),
            ("原地右转三百六十度", {"op": "rotate", "right_deg": 360}),
        ]
        for text, expected in deg_cases:
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertTrue(plan.ok, text)
            self.assertEqual(plan.source, "fastpath", text)
            self.assertEqual(plan.steps, [expected], text)

        # 3. 显式按秒原地转向仍走开环 drive，且遵循自定义 spot_turn
        dur_cases = [
            ("原地左转", -45, 1.0),
            ("原地右转", 45, 1.0),
            ("原地左转2秒", -45, 2.0),
            ("原地左转两秒", -45, 2.0),
            ("原地右转1.5秒", 45, 1.5),
            ("原地右转一秒半", 45, 1.5),
            ("原地左转半秒", -45, 0.5),
            ("原地右转两点五秒", 45, 2.5),
            ("原地左转3s", -45, 3.0),
            ("原地转圈3秒", 45, 3.0),
            ("原地调头2秒", 45, 2.0),
        ]
        for text, turn, dur in dur_cases:
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertEqual(plan.steps, [{"op": "drive", "throttle": 0, "turn": turn, "duration_s": dur}], text)

        custom = VoiceLimits(spot_turn=35, u_turn_s=1.8, spin_circle_s=4.5, max_duration_s=3.0)
        p_dur = match_fastpath("原地左转2秒", limits=custom)
        self.assertEqual(p_dur.steps, [{"op": "drive", "throttle": 0, "turn": -35, "duration_s": 2.0}])


class SchemaAndValidatorTest(unittest.TestCase):
    _base_snap = staticmethod(_make_snap)

    def test_schema_option_b_and_no_integer_bounds(self) -> None:
        self.assertEqual(OLLAMA_JSON_SCHEMA["required"], ["ok", "steps"])
        self.assertNotIn("reply", OLLAMA_JSON_SCHEMA["properties"])
        self.assertIn("reason", OLLAMA_JSON_SCHEMA["properties"])
        # 确保 GBNF 不包含 minimum/maximum 整数范围约束
        raw = json.dumps(OLLAMA_JSON_SCHEMA)
        for bad_kw in ('"minimum"', '"maximum"'):
            self.assertNotIn(bad_kw, raw)
        for phrase in ("严禁输出 track_mode", "原地转圈", "禁止用gimbal", "禁止用sonar"):
            self.assertIn(phrase, SYSTEM_PROMPT)
        lim = VoiceLimits()
        self.assertEqual((lim.spot_turn, lim.u_turn_s, lim.spin_circle_s, lim.yaw_left_sign, lim.rotate_tol_deg, lim.rotate_loose_tol_deg), (45, 2.0, 4.0, -1, 3.0, 5.0))
        self.assertLessEqual(lim.spin_circle_s, lim.max_duration_s)
        step_props = OLLAMA_JSON_SCHEMA["properties"]["steps"]["items"]["properties"]
        self.assertIn("rotate", step_props["op"]["enum"])
        self.assertIn("left_deg", step_props)
        self.assertIn("right_deg", step_props)

    def test_indoor_hard_clamping_and_reverse_duration_cap(self) -> None:
        val, snap = SafetyValidator(), self._base_snap()
        for step, exp_thr, exp_trn, exp_dur, check_reply in (
            ({"op": "drive", "throttle": 95, "turn": 100, "duration_s": 8.0}, 45, 80, 5.0, True),
            ({"op": "drive", "throttle": -80, "turn": -100, "duration_s": 4.5}, -30, -80, 2.0, False),
        ):
            ok, steps, err, clamped = val.validate(_plan(step), snap)
            self.assertTrue(ok, err)
            self.assertTrue(clamped)
            self.assertEqual((steps[0]["throttle"], steps[0]["turn"], steps[0]["duration_s"]), (exp_thr, exp_trn, exp_dur))
            if check_reply:
                self.assertIn("已限幅", format_steps_reply(steps, clamped=clamped))

        # 自定义上限覆盖
        val_custom = SafetyValidator(VoiceLimits(max_forward_throttle=35, max_reverse_throttle=20, max_turn=50))
        ok, steps, _err, clamped = val_custom.validate(_plan({"op": "drive", "throttle": 40, "turn": -70, "duration_s": 1.0}), snap)
        self.assertTrue(ok and clamped)
        self.assertEqual((steps[0]["throttle"], steps[0]["turn"]), (35, -50))

    def test_max_steps_and_total_drive_duration_rejected(self) -> None:
        val, snap = SafetyValidator(), self._base_snap()
        for steps_in, kw in (
            ([{"op": "wait", "duration_s": 0.2}] * 6, "最多 5 步"),
            ([{"op": "drive", "throttle": 25, "turn": 0, "duration_s": 4.0}] * 3, "累计移动时长"),
        ):
            ok, _s, err, _c = val.validate(_plan(*steps_in), snap)
            self.assertFalse(ok)
            self.assertIn(kw, err)

    def test_gimbal_reverse_pitch_and_yaw_polarity_plus_clamping(self) -> None:
        val = SafetyValidator()
        snap = self._base_snap(telemetry={"pitch_deg": 70, "gimbal_yaw_deg": 100})
        for step, exp, exp_clamp in (
            ({"op": "gimbal", "up": 20, "left": 30}, [{"op": "gimbal", "pitch": 50, "yaw": 70}], False),
            ({"op": "gimbal", "down": 15, "right": 25}, [{"op": "gimbal", "pitch": 85, "yaw": 125}], None),
            ({"op": "gimbal", "up": 200, "right": 200}, [{"op": "gimbal", "pitch": 15, "yaw": 170}], True),
        ):
            ok, steps, err, clamped = val.validate(_plan(step), snap)
            self.assertTrue(ok, err)
            if exp_clamp is not None:
                self.assertEqual(clamped, exp_clamp)
            self.assertEqual(steps, exp)

    def test_gimbal_default_center_by_car_type(self) -> None:
        self.assertEqual(default_gimbal_center(AKEMAN_CAPS), (65, 90))
        self.assertEqual(default_gimbal_center(ARCADE_CAPS), (80, 90))
        self.assertEqual(default_gimbal_center(None), (65, 90))

    def test_sonar_polarity_and_clamping(self) -> None:
        val, snap = SafetyValidator(), self._base_snap()
        for ang, exp, exp_c in ((180, 180, False), (-20, 0, True)):
            ok, steps, _e, clamped = val.validate(_plan({"op": "sonar", "angle": ang}), snap)
            self.assertTrue(ok)
            self.assertEqual(clamped, exp_c)
            self.assertEqual(steps, [{"op": "sonar", "angle": exp}])

    def test_unarmed_policy_option_a(self) -> None:
        val = SafetyValidator()
        snap_rc = self._base_snap(uart_drive=False, telemetry={"mode": proto.MODE_RC, "armed": False})
        plan = _plan({"op": "drive", "throttle": 25, "turn": 0, "duration_s": 1.0})
        ok, _steps, err, _c = val.validate(plan, snap_rc, auto_arm=False)
        self.assertFalse(ok)
        self.assertIn("未武装", err)
        ok, steps, err, _c = val.validate(plan, snap_rc, auto_arm=True)
        self.assertTrue(ok, err)
        self.assertTrue(steps[0].get("auto_arm"))

    def test_owner_vision_arbitration_option_a(self) -> None:
        val = SafetyValidator()
        snap_vis = self._base_snap(agent={"owner": "vision", "vision_mode": "track"})
        for step in (
            {"op": "drive", "throttle": 25, "turn": 0, "duration_s": 1.0},
            {"op": "gimbal", "up": 15},
            {"op": "sonar", "angle": 180},
            {"op": "center", "target": "gimbal"},
            {"op": "steer", "strategy": "ar"},
            {"op": "level", "level": 50},
            {"op": "mode", "chassis_mode": "rc"},
        ):
            ok, _s, err, _c = val.validate(_plan(step), snap_vis)
            self.assertFalse(ok, step)
            self.assertIn("别跟了", err)
        for step in ({"op": "stop"}, {"op": "disarm"}, {"op": "vision", "vision_mode": "stream"}, {"op": "vision", "vision_mode": "detect"}):
            ok, _s, err, _c = val.validate(_plan(step), snap_vis)
            self.assertTrue(ok, f"{step}: {err}")

    def test_strip_unintended_track_mode_when_user_did_not_specify(self) -> None:
        val, snap = SafetyValidator(), self._base_snap()
        ok, steps, err, _c = val.validate(_plan({"op": "vision", "vision_mode": "track", "track_mode": "gimbal"}), snap, raw_text="开启视觉追踪模式")
        self.assertTrue(ok, err)
        self.assertEqual(steps, [{"op": "vision", "vision_mode": "track"}])
        self.assertNotIn("track_mode", steps[0])

        ok, steps, err, _c = val.validate(
            _plan({"op": "gimbal", "up": 20}, {"op": "vision", "vision_mode": "track", "track_mode": "gimbal"}),
            snap, raw_text="云台抬头20度，然后开启视觉追踪",
        )
        self.assertTrue(ok, err)
        self.assertEqual(steps[1], {"op": "vision", "vision_mode": "track"})
        self.assertNotIn("track_mode", steps[1])

        ok, steps, err, _c = val.validate(_plan({"op": "vision", "vision_mode": "track", "track_mode": "chassis"}), snap, raw_text="切换到底盘追踪")
        self.assertTrue(ok, err)
        self.assertEqual(steps, [{"op": "vision", "vision_mode": "track", "track_mode": "chassis"}])

    def test_fw_caps_and_stationary_guard(self) -> None:
        val = SafetyValidator()
        for step, snap_ov, kw in (
            ({"op": "steer", "strategy": "ak"}, {"fw_caps": ARCADE_CAPS}, "无前轮转向舵机"),
            ({"op": "center", "target": "steering"}, {"fw_caps": ARCADE_CAPS}, "无前轮转向舵机"),
            ({"op": "steer", "strategy": "ar"}, {"telemetry": {"pwm_l": 30, "pwm_r": 30}}, "静止"),
            ({"op": "gimbal", "up": 10}, {"fw_caps": AKEMAN_CAPS & ~proto.CAP_GIMBAL}, "未装配二维云台"),
        ):
            ok, _s, err, _c = val.validate(_plan(step), self._base_snap(**snap_ov))
            self.assertFalse(ok, (step, kw))
            self.assertIn(kw, err)

    def test_peripheral_subject_guards_and_vision_mode_isolation(self) -> None:
        val, snap = SafetyValidator(), self._base_snap()
        for text in ("原地转圈", "原地调头", "向前走两秒", "向右转"):
            ok, _s, err, _c = val.validate(_plan({"op": "gimbal", "yaw": 120}), snap, raw_text=text)
            self.assertFalse(ok, text)
            self.assertIn("未指定云台，已拦截误动云台", err, text)
        for text, step in (
            ("云台抬头20度", {"op": "gimbal", "up": 20}),
            ("镜头低头15度", {"op": "gimbal", "down": 15}),
            ("摄像头往左转30度", {"op": "gimbal", "left": 30}),
            ("抬头看一眼", {"op": "gimbal", "up": 15}),
            ("往下低一点", {"op": "gimbal", "down": 10}),
            ("俯仰角调到50度", {"op": "gimbal", "pitch": 50}),
        ):
            ok, steps, err, _c = val.validate(_plan(step), snap, raw_text=text)
            self.assertTrue(ok, f"{text}: {err}")
            self.assertEqual(steps[0]["op"], "gimbal")

        for text in ("原地调头", "原地转圈", "向前走两秒"):
            ok, _s, err, _c = val.validate(_plan({"op": "sonar", "angle": 180}), snap, raw_text=text)
            self.assertFalse(ok, text)
            self.assertIn("未指定声呐，已拦截误动声呐", err, text)
        for text in ("声呐看左边", "超声波转到右边", "雷达看正前"):
            ok, steps, err, _c = val.validate(_plan({"op": "sonar", "angle": 180}), snap, raw_text=text)
            self.assertTrue(ok, f"{text}: {err}")
            self.assertEqual(steps, [{"op": "sonar", "angle": 180}])

        snap_vis = self._base_snap(agent={"owner": "vision", "vision_mode": "track"})
        ok, steps, err, _c = val.validate(
            _plan({"op": "mode", "chassis_mode": "auto_line"}, {"op": "vision", "vision_mode": "detect"}),
            snap_vis, raw_text="请把模式切换成视觉检测",
        )
        self.assertTrue(ok, err)
        self.assertEqual(steps, [{"op": "vision", "vision_mode": "detect"}])

        ok, _s, err, _c = val.validate(_plan({"op": "mode", "chassis_mode": "auto_line"}), snap, raw_text="请切到视觉检测")
        self.assertFalse(ok)
        self.assertIn("拦截误改底盘模式", err)

        ok, steps, err, _c = val.validate(
            _plan({"op": "mode", "chassis_mode": "auto_line"}, {"op": "vision", "vision_mode": "detect"}),
            snap, raw_text="切自动循迹再开启视觉检测",
        )
        self.assertTrue(ok, err)
        self.assertEqual([s["op"] for s in steps], ["mode", "vision"])

    def test_rotate_validation_clamping_imu_and_subject_guards(self) -> None:
        val, snap = SafetyValidator(), self._base_snap()
        ok, steps, err, clamped = val.validate(_plan({"op": "rotate", "left_deg": 10, "right_deg": 0}), snap, raw_text="原地左转10度")
        self.assertTrue(ok, err)
        self.assertFalse(clamped)
        self.assertEqual(steps, [{"op": "rotate", "left_deg": 10}])
        self.assertEqual(format_steps_reply(steps), "原地左转10°")

        ok, steps, err, clamped = val.validate(_plan({"op": "rotate", "right_deg": 500}), snap, raw_text="右转500度")
        self.assertTrue(ok and clamped, err)
        self.assertEqual(steps, [{"op": "rotate", "right_deg": 360}])
        self.assertIn("已限幅", format_steps_reply(steps, clamped=clamped))

        for bad in ({"op": "rotate", "left_deg": -10}, {"op": "rotate", "right_deg": 0}, {"op": "rotate", "left_deg": 10, "right_deg": 20}, {"op": "rotate"}):
            self.assertFalse(val.validate(_plan(bad), snap)[0], bad)

        for step, raw_t in (({"op": "rotate", "right_deg": 10}, "原地左转10度"), ({"op": "rotate", "left_deg": 30}, "右转30度")):
            ok, _s, err, _c = val.validate(_plan(step), snap, raw_text=raw_t)
            self.assertFalse(ok)
            self.assertIn("拦截反向", err)

        for text in ("云台左转30度", "镜头右转10度", "声呐左转45度", "云台抬头20度再左转30度"):
            ok, _s, err, _c = val.validate(_plan({"op": "rotate", "left_deg": 30}), snap, raw_text=text)
            self.assertFalse(ok, text)
            self.assertIn("误触底盘旋转", err, text)

        ok, steps, err, _c = val.validate(_plan({"op": "gimbal", "up": 20}, {"op": "rotate", "left_deg": 90}), snap, raw_text="云台抬头20度，然后原地左转90度")
        self.assertTrue(ok, err)
        self.assertEqual(len(steps), 2)
        self.assertEqual(steps[1], {"op": "rotate", "left_deg": 90})

        for bad_step in ({"op": "gimbal", "left": 10}, {"op": "sonar", "angle": 150}):
            self.assertFalse(val.validate(_plan(bad_step), snap, raw_text="原地左转10度")[0], bad_step)

        for snap_ov, kw in (({"fw_caps": AKEMAN_CAPS & ~proto.CAP_IMU}, "CAP_IMU=0"), ({"telemetry": {"imu_ok": False}}, "imu_ok=False")):
            ok, _s, err, _c = val.validate(_plan({"op": "rotate", "left_deg": 10}), self._base_snap(**snap_ov))
            self.assertFalse(ok)
            self.assertIn(kw, err)


class OllamaPlannerTest(unittest.TestCase):
    def _make_fake_conn_cls(self, captured: Dict[str, Any], responses: List[Dict[str, Any]]):
        idx = {"i": 0}

        class _FakeResp:
            def __init__(self, body: bytes, status: int = 200, reason: str = "OK") -> None:
                self._data = body
                self.status = status
                self.reason = reason

            def read(self) -> bytes:
                return self._data

        class _FakeConn:
            def __init__(self, host: str, port: int, timeout: float = 15.0) -> None:
                captured.setdefault("timeouts", []).append(timeout)
                captured["host"] = host
                captured["port"] = port
                self.closed = False
                self.sock = None

            def request(self, method: str, path: str, body: bytes = b"", headers: Optional[Dict[str, str]] = None) -> None:
                captured["method"] = method
                captured["path"] = path
                captured["headers"] = headers or {}
                captured["payload"] = json.loads(body.decode("utf-8"))

            def getresponse(self):
                spec = responses[min(idx["i"], len(responses) - 1)]
                idx["i"] += 1
                if "exc" in spec:
                    raise spec["exc"]
                raw = json.dumps(spec["body"], ensure_ascii=False).encode("utf-8")
                return _FakeResp(raw, status=spec.get("status", 200), reason=spec.get("reason", "OK"))

            def close(self) -> None:
                self.closed = True

        return _FakeConn

    def test_planner_request_format_json_num_ctx_1024_and_fence_strip(self) -> None:
        captured: Dict[str, Any] = {}
        fake_cls = self._make_fake_conn_cls(
            captured,
            [
                # 1. warmup（走 cold_timeout_s）
                {"body": {"message": {"content": json.dumps({"ok": True, "steps": [{"op": "stop"}]})}}},
                # 2. plan（走热态 timeout_s，并测试 Markdown 代码块剥离）
                {"body": {"message": {"content": '```json\n{"ok": true, "steps": [{"op": "sonar", "angle": 180}]}\n```'}}},
            ],
        )

        planner = OllamaPlanner(
            model="qwen2.5:3b",
            base_url="http://127.0.0.1:11434",
            timeout_s=8.0,
            cold_timeout_s=45.0,
        )
        with mock.patch("http.client.HTTPConnection", fake_cls):
            planner.warmup()
            plan = planner.plan("声呐看左边")

        self.assertEqual(captured["host"], "127.0.0.1")
        self.assertEqual(captured["port"], 11434)
        self.assertEqual(captured["path"], "/api/chat")
        self.assertEqual(captured["timeouts"], [45.0, 8.0])
        self.assertEqual(captured["payload"]["model"], "qwen2.5:3b")
        self.assertFalse(captured["payload"]["stream"])
        self.assertEqual(captured["payload"]["keep_alive"], "30m")
        self.assertEqual(captured["payload"]["options"]["temperature"], 0)
        self.assertEqual(captured["payload"]["options"]["num_ctx"], 1024)
        self.assertEqual(captured["payload"]["format"], "json")
        self.assertEqual(captured["payload"]["messages"][0]["content"], SYSTEM_PROMPT)

        self.assertTrue(plan.ok)
        self.assertEqual(plan.steps, [{"op": "sonar", "angle": 180}])
        self.assertEqual(plan.reason, "")

    def test_planner_strict_validation_errors_and_abort_inflight(self) -> None:
        captured: Dict[str, Any] = {}
        planner = OllamaPlanner(base_url="http://127.0.0.1:11434", timeout_s=5.0, cold_timeout_s=5.0)

        # 1. 连接错误
        err_cls = self._make_fake_conn_cls(captured, [{"exc": OSError("connection refused")}])
        with mock.patch("http.client.HTTPConnection", err_cls):
            with self.assertRaises(RuntimeError) as ctx:
                planner.plan("前进一秒")
        self.assertIn("无法连接 Ollama", str(ctx.exception))

        # 2. 合法拒答 + 严格键名/类型拦截（禁 clear_failsafe、禁非 bool ok、禁 query）
        val_cls = self._make_fake_conn_cls(
            captured,
            [
                {"body": {"message": {"content": json.dumps({"ok": False, "steps": [], "reason": "仅支持小车控制"})}}},
                {"body": {"message": {"content": json.dumps({"ok": True, "steps": [{"op": "mode", "chassis_mode": "offboard", "clear_failsafe": True}]})}}},
                {"body": {"message": {"content": json.dumps({"ok": "yes", "steps": []})}}},
                {"body": {"message": {"content": json.dumps({"ok": True, "steps": [{"op": "query", "topic": "mode"}]})}}},
                {"body": {"message": {"content": json.dumps({"ok": True, "steps": [{"op": "drive", "throttle": True}]})}}},
            ],
        )
        with mock.patch("http.client.HTTPConnection", val_cls):
            p_rej = planner.plan("今天天气怎么样")
            self.assertFalse(p_rej.ok)
            self.assertEqual(p_rej.reason, "仅支持小车控制")

            p_bad_key = planner.plan("清除故障")
            self.assertFalse(p_bad_key.ok)
            self.assertIn("非法字段", p_bad_key.reason)

            p_bad_ok = planner.plan("test")
            self.assertFalse(p_bad_ok.ok)
            self.assertIn("布尔字段 ok", p_bad_ok.reason)

            p_bad_op = planner.plan("现在什么模式")
            self.assertFalse(p_bad_op.ok)
            self.assertIn("非法操作类型", p_bad_op.reason)

            p_bad_type = planner.plan("往前走")
            self.assertFalse(p_bad_type.ok)
            self.assertIn("类型非法", p_bad_type.reason)

        # 3. abort_inflight() 立即关闭在途 socket 并唤醒阻塞的 plan()
        started = threading.Event()
        unblocked = threading.Event()

        class _BlockingConn:
            def __init__(self, host: str, port: int, timeout: float = 15.0) -> None:
                self.sock = None

            def request(self, method: str, path: str, body: bytes = b"", headers: Optional[Dict[str, str]] = None) -> None:
                started.set()

            def getresponse(self):
                unblocked.wait(timeout=3.0)
                raise OSError("socket closed by abort")

            def close(self) -> None:
                unblocked.set()

        err_box: List[str] = []
        with mock.patch("http.client.HTTPConnection", _BlockingConn):
            th = threading.Thread(
                target=lambda: self._capture_err(planner, "往前蹭一下", err_box),
                daemon=True,
            )
            th.start()
            self.assertTrue(started.wait(timeout=1.0))
            closed = planner.abort_inflight()
            self.assertEqual(closed, 1)
            th.join(timeout=1.5)
        self.assertTrue(err_box and "主动中止" in err_box[0])

    @staticmethod
    def _capture_err(planner: OllamaPlanner, text: str, box: List[str]) -> None:
        try:
            planner.plan(text)
        except Exception as exc:  # noqa: BLE001
            box.append(str(exc))


class DemoEndToEndTest(unittest.TestCase):
    def test_akeman_demo_full_lifecycle_and_track_mode_preserved(self) -> None:
        gs, demo = _make_demo_gs("akeman", with_vision=True)
        try:
            planner = _StubPlanner({
                "往前走半秒": VoicePlan(ok=True, steps=[{"op": "drive", "throttle": 30, "turn": 0, "duration_s": 0.25}]),
                "云台抬头20度再左转30度": VoicePlan(ok=True, steps=[{"op": "gimbal", "up": 20, "left": 30}]),
                "云台回中": VoicePlan(ok=True, steps=[{"op": "center", "target": "gimbal"}]),
                "声呐看左边": VoicePlan(ok=True, steps=[{"op": "sonar", "angle": 180}]),
                "开启视觉追踪": VoicePlan(ok=True, steps=[{"op": "vision", "vision_mode": "track", "track_mode": "gimbal"}]),
                "云台低头10度": VoicePlan(ok=True, steps=[{"op": "gimbal", "down": 10}]),
            })
            vc = _VClock(on_advance=lambda dt: (demo.step(dt, emit_telemetry=True), gs._drain_serial()))
            ctrl = VoiceController(gs, planner, auto_arm=False, slice_s=0.02, clock=vc.now, sleep=vc.sleep)

            # 1. 未武装时 auto_arm=False 应拒绝移动
            r_rej = ctrl.execute_text("往前走半秒")
            self.assertFalse(r_rej.ok)
            self.assertEqual(r_rej.status, "rejected")
            self.assertIn("未武装", r_rej.reply)

            # 2. 开启 auto_arm 后自动进入 Offboard+Arm 并完成移动后归零保活
            ctrl.set_auto_arm(True)
            r_drv = ctrl.execute_text("往前走半秒")
            self.assertTrue(r_drv.ok, r_drv.reply)
            snap = gs.snapshot()
            self.assertEqual(snap["telemetry"]["mode"], proto.MODE_OFFBOARD)
            self.assertTrue(snap["telemetry"]["armed"])
            self.assertTrue(snap["uart_drive"])
            self.assertEqual((snap["cmd_throttle"], snap["cmd_turn"]), (0, 0))

            # 3. 云台抬头20°+左转30°（起点 akeman 65°/90° -> 目标 45°/60°）
            r_gm = ctrl.execute_text("云台抬头20度再左转30度")
            self.assertTrue(r_gm.ok, r_gm.reply)
            self.assertEqual(r_gm.steps, [{"op": "gimbal", "pitch": 45, "yaw": 60}])
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["pitch_deg"] == 45
                                       and gs.snapshot()["telemetry"]["gimbal_yaw_deg"] == 60))

            # 4. 云台回中（akeman 回 65°/90°）
            r_ctr = ctrl.execute_text("云台回中")
            self.assertTrue(r_ctr.ok, r_ctr.reply)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["pitch_deg"] == 65
                                       and gs.snapshot()["telemetry"]["gimbal_yaw_deg"] == 90))

            # 5. 声呐看左边 -> 180°
            r_son = ctrl.execute_text("声呐看左边")
            self.assertTrue(r_son.ok, r_son.reply)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["sonar_deg"] == 180))

            # 6. 开启视觉追踪：LLM 误带 track_mode="gimbal" 被剥离，车端原 track_mode="cascade" 保持不变
            r_vis = ctrl.execute_text("开启视觉追踪")
            self.assertTrue(r_vis.ok, r_vis.reply)
            self.assertEqual(gs.snapshot()["agent"]["owner"], "vision")
            self.assertEqual(gs.snapshot()["agent"]["vision_mode"], "track")
            self.assertEqual(gs.snapshot()["agent"]["track_mode"], "cascade")

            # 7. OwnerVision 中直控被拒绝
            r_blk = ctrl.execute_text("云台低头10度")
            self.assertFalse(r_blk.ok)
            self.assertIn("别跟了", r_blk.reply)

            # 8. “别跟了” 0ms Fast-Path 撤防退权，不触发 LLM 且不锁存 Failsafe
            calls_before = len(planner.calls)
            r_dis = ctrl.execute_text("别跟了")
            self.assertTrue(r_dis.ok, r_dis.reply)
            self.assertEqual(r_dis.source, "fastpath")
            self.assertEqual(len(planner.calls), calls_before)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["agent"]["owner"] == "pc"
                                       and not gs.snapshot()["telemetry"]["armed"]
                                       and not gs.snapshot()["telemetry"]["failsafe"]))

            # 9. “急停” 0ms Fast-Path 锁存 Failsafe
            r_stp = ctrl.execute_text("急停")
            self.assertTrue(r_stp.ok)
            self.assertEqual(r_stp.source, "fastpath")
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["failsafe"]))
        finally:
            gs.close()

    def test_arcade_gimbal_center_is_80_deg_and_steer_blocked(self) -> None:
        gs, _demo = _make_demo_gs("arcade", with_vision=False)
        try:
            planner = _StubPlanner({
                "云台转到50度": VoicePlan(ok=True, steps=[{"op": "gimbal", "pitch": 50, "yaw": 120}]),
                "云台回中": VoicePlan(ok=True, steps=[{"op": "center", "target": "gimbal"}]),
                "切阿克曼": VoicePlan(ok=True, steps=[{"op": "steer", "strategy": "ak"}]),
            })
            ctrl = VoiceController(gs, planner, slice_s=0.02)

            self.assertTrue(ctrl.execute_text("云台转到50度").ok)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["pitch_deg"] == 50))

            self.assertTrue(ctrl.execute_text("云台回中").ok)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["pitch_deg"] == 80
                                       and gs.snapshot()["telemetry"]["gimbal_yaw_deg"] == 90))

            r_steer = ctrl.execute_text("切阿克曼")
            self.assertFalse(r_steer.ok)
            self.assertIn("无前轮转向舵机", r_steer.reply)
        finally:
            gs.close()

    def test_interruptible_drive_and_obstacle_abort_allows_reverse(self) -> None:
        gs, demo = _make_demo_gs("akeman", with_vision=False)
        try:
            self.assertTrue(gs.enter_link_and_arm())
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["armed"]))

            # 1. 2s 长移动可被 cancel_all() 立即打断并归零
            executor = StepExecutor(gs, slice_s=0.02)
            holder: List[Any] = []
            t0 = time.monotonic()
            th = threading.Thread(
                target=lambda: holder.append(
                    executor.execute_steps([{"op": "drive", "throttle": 30, "turn": 0, "duration_s": 2.0}])
                ),
                daemon=True,
            )
            th.start()
            self.assertTrue(_wait_cond(lambda: executor.running and gs.snapshot()["cmd_throttle"] == 30))
            executor.cancel_all()
            th.join(timeout=0.5)
            elapsed = time.monotonic() - t0
            self.assertFalse(th.is_alive())
            self.assertLess(elapsed, 0.6)
            self.assertEqual(holder[0].status, "cancelled")
            self.assertEqual(gs.snapshot()["cmd_throttle"], 0)

            # 2. 前方 200mm 障碍中止前进，但放行倒车脱困
            demo.set_obstacle_distance(200)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["obstacle"]))
            vc_obs = _VClock(on_advance=lambda dt: (demo.step(dt, emit_telemetry=True), gs._drain_serial()))
            ex_obs = StepExecutor(gs, slice_s=0.02, clock=vc_obs.now, sleep=vc_obs.sleep)
            r_fwd = ex_obs.execute_steps([{"op": "drive", "throttle": 25, "turn": 0, "duration_s": 0.5}])
            self.assertFalse(r_fwd.ok)
            self.assertIn("前方遇障", r_fwd.reply)

            r_rev = ex_obs.execute_steps([{"op": "drive", "throttle": -25, "turn": 0, "duration_s": 0.2}])
            self.assertTrue(r_rev.ok, r_rev.reply)
            self.assertEqual(gs.snapshot()["cmd_throttle"], 0)
        finally:
            gs.close()

    def test_early_failsafe_rejects_motion_without_llm_and_hints_arm(self) -> None:
        gs, _demo = _make_demo_gs("akeman", with_vision=True)
        try:
            planner = _StubPlanner({
                "让小车小心往前蹭一下": VoicePlan(ok=True, steps=[{"op": "drive", "throttle": 25, "turn": 0, "duration_s": 0.2}]),
                "云台转到50度": VoicePlan(ok=True, steps=[{"op": "gimbal", "pitch": 50, "yaw": 90}]),
            })
            vc = _VClock(on_advance=lambda dt: (_demo.step(dt, emit_telemetry=True), gs._drain_serial()))
            ctrl = VoiceController(gs, planner, auto_arm=True, slice_s=0.02, clock=vc.now, sleep=vc.sleep)

            # 触发急停锁存 Failsafe
            self.assertTrue(ctrl.execute_text("急停").ok)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["failsafe"]))

            # 1. 规则命中的移动指令在 fs=True 时 0ms 拒绝，0 LLM 调用，提示 :arm 与专用清锁口令
            r_fwd = ctrl.execute_text("往前走两秒")
            self.assertFalse(r_fwd.ok)
            self.assertEqual(r_fwd.status, "rejected")
            self.assertEqual(r_fwd.source, "fastpath")
            self.assertEqual(r_fwd.latency_ms, 0.0)
            self.assertIn(":arm", r_fwd.reply)
            self.assertIn("确认安全清除故障并武装", r_fwd.reply)
            self.assertEqual(len(planner.calls), 0)

            # 1b. 自由口语移动指令在 fs=True 时由 state_gate 0ms 提前拦截，绝不调用 LLM
            r_free = ctrl.execute_text("让小车小心往前蹭一下")
            self.assertFalse(r_free.ok)
            self.assertEqual(r_free.status, "rejected")
            self.assertEqual(r_free.source, "local")
            self.assertEqual(r_free.latency_ms, 0.0)
            self.assertIn(":arm", r_free.reply)
            self.assertEqual(len(planner.calls), 0)

            # 2. 原地旋转、普通切 Offboard、不带“确认安全”的清除故障在 fs=True 时均 0ms 拒绝且不解封 Failsafe
            for blocked in ("原地转圈", "切到Offboard", "清除故障"):
                r_blk = ctrl.execute_text(blocked)
                self.assertFalse(r_blk.ok, blocked)
                self.assertEqual(r_blk.status, "rejected", blocked)
                self.assertEqual(len(planner.calls), 0, blocked)
                self.assertTrue(gs.snapshot()["telemetry"]["failsafe"], blocked)

            # 3. _print_state 在 fs=True 时也提示 :arm
            buf = io.StringIO()
            with mock.patch("sys.stdout", buf):
                voice_cli._print_state(gs)
            self.assertIn(":arm", buf.getvalue())

            # 4. 非移动外设指令（0ms 规则与 LLM 兜底）在 fs=True 时仍可正常执行
            r_gm = ctrl.execute_text("云台抬头20度")
            self.assertTrue(r_gm.ok, r_gm.reply)
            self.assertEqual(len(planner.calls), 0)
            r_gm_llm = ctrl.execute_text("云台转到50度")
            self.assertTrue(r_gm_llm.ok, r_gm_llm.reply)
            self.assertEqual(len(planner.calls), 1)
            r_son = ctrl.execute_text("声呐看左边")
            self.assertTrue(r_son.ok, r_son.reply)

            # 5. 决策 1-B：专用确认清锁口令可解除 Failsafe 并进入 Offboard+Arm，随后移动恢复正常
            r_unlock = ctrl.execute_text("确认安全清除故障并武装")
            self.assertTrue(r_unlock.ok, r_unlock.reply)
            self.assertEqual(r_unlock.source, "fastpath")
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["armed"] and not gs.snapshot()["telemetry"]["failsafe"]))
            r_go = ctrl.execute_text("往前走半秒")
            self.assertTrue(r_go.ok, r_go.reply)
        finally:
            gs.close()


class _FakeRecorder:
    """离线可控 PTT 录音桩，用于验证 VoiceController 录音/松开/中止闭环。"""

    def __init__(self, pcm: bytes = b"\x00\x10" * 1600, max_duration_s: float = 10.0) -> None:
        self.pcm = pcm
        self.sample_rate = 16000
        self.max_duration_s = max_duration_s
        self.started = 0
        self.stopped = 0
        self.aborted = 0
        self.is_recording = False

    def start(self) -> str:
        self.started += 1
        self.is_recording = True
        return "fake"

    def stop(self) -> bytes:
        self.stopped += 1
        self.is_recording = False
        return self.pcm

    def abort(self) -> None:
        self.aborted += 1
        self.is_recording = False


class _FakeASR:
    """离线可控 ASR 桩，支持配置转写文本与延迟。"""

    def __init__(self, text: str, delay_s: float = 0.0) -> None:
        self.text = text
        self.delay_s = delay_s
        self.calls: List[int] = []

    def transcribe_pcm16(self, pcm: bytes, sample_rate: int = 16000) -> str:
        self.calls.append(len(pcm))
        if self.delay_s > 0:
            time.sleep(self.delay_s)
        return self.text


class ASRAndPhase4GuardrailsTest(unittest.TestCase):
    def test_soft_dependency_import_and_model_dir_resolution(self) -> None:
        # 顶层导入 voice.asr 绝不触发 sherpa_onnx 硬导入
        self.assertNotIn("sherpa_onnx", sys.modules)

        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(ENV_ASR_MODEL_DIR, None)
            self.assertEqual(resolve_model_dir(), DEFAULT_ASR_MODEL_DIR)
        with mock.patch.dict(os.environ, {ENV_ASR_MODEL_DIR: "/tmp/custom-sv-env"}):
            self.assertEqual(resolve_model_dir(), Path("/tmp/custom-sv-env"))
            self.assertEqual(resolve_model_dir("/tmp/cli-override"), Path("/tmp/cli-override"))

        # 缺失 sherpa_onnx 时返回清晰安装指引（availability 与 transcribe 均不崩溃）
        asr = LocalASR(model_dir="/tmp/nonexistent-sv")
        with mock.patch("importlib.util.find_spec", return_value=None):
            ok, msg = asr.availability()
        self.assertFalse(ok)
        self.assertIn("requirements-voice.txt", msg)

        with mock.patch("importlib.import_module", side_effect=ImportError("no sherpa_onnx")):
            with self.assertRaises(ASRError) as ctx:
                asr.transcribe_pcm16(b"\x01\x02" * 1600, min_duration_s=0, min_rms=0)
        self.assertIn("requirements-voice.txt", str(ctx.exception))

        # 已装 sherpa_onnx 但缺模型文件时提示下载脚本与目录覆盖方式
        fake_mod = types.ModuleType("sherpa_onnx")
        with tempfile.TemporaryDirectory() as td:
            asr_empty = LocalASR(model_dir=td)
            with mock.patch("importlib.util.find_spec", return_value=object()):
                ok, msg = asr_empty.availability()
            self.assertFalse(ok)
            self.assertIn("download-asr-model.sh", msg)
            self.assertIn("--asr-model-dir", msg)

            with mock.patch("importlib.import_module", return_value=fake_mod):
                with self.assertRaises(ASRError) as ctx2:
                    asr_empty.transcribe_pcm16(b"\x01\x02" * 1600, min_duration_s=0, min_rms=0)
            self.assertIn("download-asr-model.sh", str(ctx2.exception))

    def test_local_asr_forces_cpu_provider_and_converts_pcm16(self) -> None:
        # S16_LE 归一化与奇数字节容错
        pcm = struct.pack("<3h", 0, 16384, -32768) + b"\xff"
        floats = pcm16_to_float32(pcm)
        self.assertEqual(len(floats), 3)
        self.assertAlmostEqual(floats[0], 0.0, places=5)
        self.assertAlmostEqual(floats[1], 0.5, places=5)
        self.assertAlmostEqual(floats[2], -1.0, places=5)

        captured_kwargs: Dict[str, Any] = {}
        captured_wave: Dict[str, Any] = {}

        class _FakeStream:
            def __init__(self) -> None:
                self.result = types.SimpleNamespace(text="<|zh|><|NEUTRAL|>  声呐看左边 ")

            def accept_waveform(self, sr: int, samples: List[float]) -> None:
                captured_wave["sr"] = sr
                captured_wave["len"] = len(samples)

        class _FakeRecognizer:
            @classmethod
            def from_sense_voice(cls, **kw):
                captured_kwargs.update(kw)
                return cls()

            def create_stream(self):
                return _FakeStream()

            def decode_stream(self, _stream) -> None:
                pass

        fake_mod = types.ModuleType("sherpa_onnx")
        fake_mod.OfflineRecognizer = _FakeRecognizer

        with tempfile.TemporaryDirectory() as td:
            (Path(td) / "model.int8.onnx").write_bytes(b"fake-onnx")
            (Path(td) / "tokens.txt").write_text("a 0\n", encoding="utf-8")
            asr = LocalASR(model_dir=td)
            with mock.patch("importlib.import_module", return_value=fake_mod):
                text = asr.transcribe_pcm16(b"\x00\x01" * 1600, sample_rate=16000, min_duration_s=0, min_rms=0)

        self.assertEqual(text, "声呐看左边")
        self.assertEqual(captured_kwargs["provider"], "cpu")
        self.assertTrue(captured_kwargs["model"].endswith("model.int8.onnx"))
        self.assertTrue(captured_kwargs["tokens"].endswith("tokens.txt"))
        self.assertEqual(captured_wave, {"sr": 16000, "len": 1600})

    def test_ptt_recorder_arecord_fallback_max_duration_and_cleanup(self) -> None:
        # 1. sounddevice 缺失时自动回退 arecord，验证参数、最长录音截断与子进程回收
        launched: Dict[str, Any] = {}

        class _FakeStdout:
            def __init__(self) -> None:
                self.closed = False
                self._n = 0

            def read(self, size: int) -> bytes:
                if self.closed or self._n >= 40:
                    return b""
                self._n += 1
                time.sleep(0.005)
                return b"\x01\x00" * min(size // 2, 1024)

            def close(self) -> None:
                self.closed = True

        class _FakeProc:
            def __init__(self, cmd, stdout=None, stderr=None) -> None:
                launched["cmd"] = cmd
                self.stdout = _FakeStdout()
                self.stderr = io.BytesIO(b"")
                self.terminated = False
                self._rc: Optional[int] = None

            def poll(self):
                return self._rc

            def terminate(self) -> None:
                self.terminated = True
                self._rc = -15
                self.stdout.close()

            def wait(self, timeout=None):
                return self._rc

            def kill(self) -> None:
                self._rc = -9

        fake_proc_holder: List[_FakeProc] = []

        def _fake_popen(cmd, stdout=None, stderr=None):
            p = _FakeProc(cmd, stdout=stdout, stderr=stderr)
            fake_proc_holder.append(p)
            return p

        # 0.1s 上限 = 3200 字节；确认超时/达到字节上限自动停录并保留缓冲供 stop() 取走
        rec = PTTRecorder(sample_rate=16000, channels=1, max_duration_s=0.1, arecord_path="/usr/bin/arecord")
        with (
            mock.patch.object(rec, "_try_import_sounddevice", return_value=None),
            mock.patch("os.access", return_value=True),
            mock.patch("subprocess.Popen", side_effect=_fake_popen),
        ):
            backend = rec.start()
            self.assertEqual(backend, "arecord")
            self.assertEqual(
                launched["cmd"],
                ["/usr/bin/arecord", "-q", "-t", "raw", "-f", "S16_LE", "-r", "16000", "-c", "1"],
            )
            self.assertTrue(_wait_cond(lambda: rec.timed_out, timeout_s=0.8))
            pcm = rec.stop()
            self.assertEqual(len(pcm), 3200)
            self.assertTrue(fake_proc_holder[0].terminated)
            self.assertTrue(fake_proc_holder[0].stdout.closed)

        # 2. abort() 立即回收子进程并丢弃数据
        rec2 = PTTRecorder(sample_rate=16000, channels=1, max_duration_s=5.0, arecord_path="/usr/bin/arecord")
        with (
            mock.patch.object(rec2, "_try_import_sounddevice", return_value=None),
            mock.patch("os.access", return_value=True),
            mock.patch("subprocess.Popen", side_effect=_fake_popen),
        ):
            rec2.start()
            rec2.abort()
            self.assertFalse(rec2.is_recording)
            self.assertTrue(fake_proc_holder[-1].terminated)
            self.assertEqual(rec2.stop(), b"")

        # 3. arecord 异常退出且无音频时应返回可读 stderr 报错
        class _FailProc:
            def __init__(self, *_a, **_kw) -> None:
                self.stdout = io.BytesIO(b"")
                self.stderr = io.BytesIO(b"arecord: audio open error: Device or resource busy\n")
                self._rc = 1

            def poll(self):
                return self._rc

            def terminate(self) -> None:
                pass

            def wait(self, timeout=None):
                return self._rc

            def kill(self) -> None:
                pass

        rec_fail = PTTRecorder(arecord_path="/usr/bin/arecord")
        with (
            mock.patch.object(rec_fail, "_try_import_sounddevice", return_value=None),
            mock.patch("os.access", return_value=True),
            mock.patch("subprocess.Popen", side_effect=_FailProc),
        ):
            rec_fail.start()
            time.sleep(0.03)
            with self.assertRaises(ASRError) as ctx_fail:
                rec_fail.stop()
            self.assertIn("Device or resource busy", str(ctx_fail.exception))

        # 4. sounddevice 与 arecord 均缺失时给出清晰错误
        rec3 = PTTRecorder()
        with (
            mock.patch.object(rec3, "_try_import_sounddevice", return_value=None),
            mock.patch.object(rec3, "_find_arecord", return_value=None),
        ):
            with self.assertRaises(ASRError) as ctx:
                rec3.start()
            self.assertIn("alsa-utils", str(ctx.exception))

    def test_mock_asr_to_fastpath_stop_and_normal_execution_plus_cancel(self) -> None:
        gs, _demo = _make_demo_gs("akeman", with_vision=False)
        try:
            planner = _StubPlanner({
                "声呐看左边": VoicePlan(ok=True, steps=[{"op": "sonar", "angle": 180}]),
            })
            rec = _FakeRecorder()
            asr_stop = _FakeASR("急停")
            ctrl = VoiceController(gs, planner, recorder=rec, asr=asr_stop, slice_s=0.02)

            # 1. Mock ASR 返回“急停” -> 0ms Fast-Path，不调用 LLM，触发 Failsafe
            self.assertTrue(ctrl.start_ptt())
            self.assertTrue(ctrl.status_snapshot()["recording"])
            self.assertTrue(ctrl.stop_ptt_and_submit())
            self.assertTrue(_wait_cond(lambda: ctrl.status_snapshot()["state"] == "done"))
            self.assertEqual(ctrl.status_snapshot()["source"], "fastpath")
            self.assertEqual(len(planner.calls), 0)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["failsafe"]))

            # 2. 切正常指令：Mock ASR 返回“声呐看左边” -> 经 Planner 执行到 180°
            ctrl._asr = _FakeASR("声呐看左边")
            self.assertTrue(ctrl.start_ptt())
            self.assertTrue(ctrl.stop_ptt_and_submit())
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["sonar_deg"] == 180))

            # 3. ASR 后台转写期间调用 cancel_all()，过期转写结果必须被丢弃且不再执行
            ctrl._asr = _FakeASR("声呐看左边", delay_s=0.03)
            calls_before = len(planner.calls)
            self.assertTrue(ctrl.start_ptt())
            self.assertTrue(ctrl.stop_ptt_and_submit())
            ctrl.cancel_all(reason="急停取消")
            time.sleep(0.05)
            self.assertEqual(len(planner.calls), calls_before)
            self.assertEqual(ctrl.status_snapshot()["state"], "cancelled")
        finally:
            gs.close()

    def test_max_throttle_scaling_and_dry_run_sends_zero_frames(self) -> None:
        # 1. 按比例收紧上限，且绝不放宽默认 45/30 上限
        lim30 = scale_voice_limits(30)
        self.assertEqual((lim30.max_forward_throttle, lim30.max_reverse_throttle), (30, 20))
        lim15 = scale_voice_limits(15)
        self.assertEqual((lim15.max_forward_throttle, lim15.max_reverse_throttle), (15, 10))
        lim80 = scale_voice_limits(80)
        self.assertEqual((lim80.max_forward_throttle, lim80.max_reverse_throttle), (45, 30))
        with self.assertRaises(ValueError):
            scale_voice_limits(0)

        # 2. 已连车时 --dry-run + --max-throttle 30 校验钳位但 0 帧下发
        gs, _demo = _make_demo_gs("akeman", with_vision=False)
        try:
            self.assertTrue(gs.enter_link_and_arm())
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["armed"]))
            sent_after: List[Any] = []
            orig_send = gs.client.send

            def _spy_send(dev, cmd, payload=b""):
                sent_after.append((dev, cmd, payload))
                return orig_send(dev, cmd, payload)

            planner = _StubPlanner({
                "快点往前走两秒": VoicePlan(ok=True, steps=[{"op": "drive", "throttle": 45, "turn": 0, "duration_s": 2.0}]),
                "后退两秒": VoicePlan(ok=True, steps=[{"op": "drive", "throttle": -30, "turn": 0, "duration_s": 1.0}]),
            })
            ctrl = VoiceController(gs, planner, limits=lim30, dry_run=True, slice_s=0.02)
            with mock.patch.object(gs.client, "send", side_effect=_spy_send):
                r_fwd = ctrl.execute_text("快点往前走两秒")
                r_rev = ctrl.execute_text("后退两秒")
                r_stp = ctrl.execute_text("急停")

            self.assertTrue(r_fwd.ok)
            self.assertTrue(r_fwd.clamped)
            self.assertEqual(r_fwd.steps[0]["throttle"], 30)
            self.assertEqual(r_fwd.executed_steps, 0)
            self.assertIn("[预演]", r_fwd.reply)

            self.assertTrue(r_rev.ok)
            self.assertTrue(r_rev.clamped)
            self.assertEqual(r_rev.steps[0]["throttle"], -20)
            self.assertEqual(r_rev.executed_steps, 0)

            self.assertTrue(r_stp.ok)
            self.assertEqual(r_stp.source, "fastpath")
            self.assertEqual(r_stp.executed_steps, 0)
            # 过滤掉 150ms 保活零速心跳，确认 dry-run 未发出任何油门/急停帧
            non_zero_or_stop = [
                x for x in sent_after
                if not (x[0] == proto.DEV_CHASSIS and x[1] == proto.CMD_CHASSIS_DRIVE and x[2] == b"\x00\x00")
            ]
            self.assertEqual(non_zero_or_stop, [])
        finally:
            gs.close()

        # 3. 未连车时 voice_cli --dry-run 亦可独立跑通（0 串口/UDP I/O）
        buf = io.StringIO()
        with mock.patch("sys.stdout", buf):
            rc = voice_cli.main(["--dry-run", "--max-throttle", "30", "--no-warmup", "--cmd", "急停"])
        self.assertEqual(rc, 0)
        self.assertIn("[预演]", buf.getvalue())


class _FakeRotateGS:
    """可控虚拟底盘桩：精确驱动 yaw_deg / rx_count / imu_ok / failsafe 以测试所有闭环边界。"""

    def __init__(
        self,
        *,
        yaw_deg: float = 0.0,
        yaw_left_sign: int = -1,
        rate_dps_per_100: float = 90.0,
        wrap_mode: str = "pm180",  # "pm180" | "0_360"
        stuck: bool = False,
        imu_ok: bool = True,
        fw_caps: int = AKEMAN_CAPS,
        auto_advance_rx: bool = True,
        stiction_turn: int = 0,
        coast_deg_per_100: float = 0.0,
        fixed_pulse_step_deg: float = 0.0,
        clock=time.monotonic,
    ) -> None:
        self._lock = threading.Lock()
        self._clock = clock
        self.yaw_deg = float(yaw_deg)
        self.yaw_left_sign = 1 if yaw_left_sign >= 0 else -1
        self.rate_dps_per_100 = float(rate_dps_per_100)
        self.wrap_mode = wrap_mode
        self.stuck = stuck
        self.imu_ok = imu_ok
        self.fw_caps = fw_caps
        self.auto_advance_rx = auto_advance_rx
        self.stiction_turn = max(0, int(stiction_turn))
        self.coast_deg_per_100 = max(0.0, float(coast_deg_per_100))
        self.fixed_pulse_step_deg = max(0.0, float(fixed_pulse_step_deg))
        self.failsafe = False
        self.connected = True
        self.uart_drive = True
        self.armed = True
        self.mode = proto.MODE_OFFBOARD
        self.cmd_throttle = 0
        self.cmd_turn = 0
        self.rx_count = 1
        self.telemetry_age_s: Optional[float] = 0.02
        self._last_mono = self._clock()
        self.drive_log: List[tuple[int, int]] = []
        self.logs: List[tuple[str, str]] = []

    def _wrap(self, v: float) -> float:
        if self.wrap_mode == "0_360":
            return v % 360.0
        return wrap180(v)

    def _integrate_locked(self) -> None:
        now = self._clock()
        dt = max(0.0, now - self._last_mono)
        self._last_mono = now
        if self.auto_advance_rx:
            self.rx_count += 1
        if (
            not self.stuck
            and self.armed
            and not self.failsafe
            and self.cmd_turn != 0
            and self.fixed_pulse_step_deg <= 0.0
            and abs(self.cmd_turn) >= self.stiction_turn
        ):
            dyaw = -self.yaw_left_sign * (self.cmd_turn / 100.0) * self.rate_dps_per_100 * dt
            self.yaw_deg = self._wrap(self.yaw_deg + dyaw)

    def set_drive_target(self, throttle: int, turn: int) -> None:
        with self._lock:
            self._integrate_locked()
            prev_turn = self.cmd_turn
            new_turn = int(turn)
            if not self.stuck and self.armed and not self.failsafe and prev_turn != 0 and new_turn == 0:
                if self.fixed_pulse_step_deg > 0.0:
                    sign = 1 if prev_turn > 0 else -1
                    dyaw = -self.yaw_left_sign * sign * self.fixed_pulse_step_deg
                    self.yaw_deg = self._wrap(self.yaw_deg + dyaw)
                elif self.coast_deg_per_100 > 0.0 and abs(prev_turn) >= self.stiction_turn:
                    dyaw = -self.yaw_left_sign * (prev_turn / 100.0) * self.coast_deg_per_100
                    self.yaw_deg = self._wrap(self.yaw_deg + dyaw)
            self.cmd_throttle = int(throttle)
            self.cmd_turn = new_turn
            self.drive_log.append((int(throttle), new_turn))

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            self._integrate_locked()
            return _make_snap(
                connected=self.connected, is_udp=False, agent=None, fw_caps=self.fw_caps,
                uart_drive=self.uart_drive, telemetry_rx_count=self.rx_count,
                telemetry_age_s=self.telemetry_age_s, cmd_throttle=self.cmd_throttle, cmd_turn=self.cmd_turn,
                telemetry={
                    "mode": self.mode, "armed": self.armed, "failsafe": self.failsafe,
                    "failsafe_reason_name": "DISARMED" if self.failsafe else "NONE",
                    "imu_ok": self.imu_ok, "yaw_deg": round(self.yaw_deg, 2),
                },
            )

    def log(self, level: str, msg: str) -> None:
        with self._lock:
            self.logs.append((str(level), str(msg)))


class ClosedLoopRotateTest(unittest.TestCase):
    @staticmethod
    def _mk_rot(gs_kw: Dict[str, Any], lim: Optional[VoiceLimits] = None, **ex_kw: Any):
        vc = _VClock()
        gs = _FakeRotateGS(clock=vc.now, **gs_kw)
        ex = StepExecutor(gs, limits=lim, slice_s=0.015, clock=vc.now, sleep=vc.sleep, **ex_kw)
        return gs, ex

    @staticmethod
    def _mk_vdemo(car: str = "akeman", **demo_kw: Any):
        gs, vc = GroundStation(poll_interval_s=0.002), _VClock()
        demo = DemoCarClient(car=car, clock=vc.now, auto_loop=False, **demo_kw)
        gs.client = demo
        gs.connect_serial(f"demo://{car}", 115200)
        gs._drain_serial()

        def _adv(dt: float) -> None:
            demo.step(dt, emit_telemetry=True)
            gs._drain_serial()
            with gs._lock:
                if gs.uart_drive:
                    demo._last_link_mono = vc.now()

        vc._on_advance = _adv
        return gs, demo, vc

    def test_wrap180_boundaries_pm180_and_0_360(self) -> None:
        for val, exp in (
            (0.0, 0.0), (10.0, 10.0), (-10.0, -10.0), (180.0, 180.0), (-180.0, 180.0),
            (360.0, 0.0), (-360.0, 0.0), (540.0, 180.0),
            (-179.0 - 179.0, 2.0), (179.0 - (-179.0), -2.0),
            (1.0 - 359.0, 2.0), (359.0 - 1.0, -2.0),
        ):
            self.assertAlmostEqual(wrap180(val), exp)

    def test_pulse_trim_10deg_convergence_and_boundary_crossing(self) -> None:
        # 1. ±180° 边界起点 175° 左转 10° -> 应越过 +180° 收敛到 -175° ± 2° 且仅用短脉冲微调
        lim = VoiceLimits(yaw_left_sign=1, rotate_tol_deg=2.0, rotate_pulse_min_turn=35, rotate_spot_turn=55, rotate_pulse_ms=100)
        gs, ex = self._mk_rot(dict(yaw_deg=175.0, yaw_left_sign=1, rate_dps_per_100=90.0, wrap_mode="pm180"), lim, rotate_settle_s=0.04)
        res = ex.execute_steps([{"op": "rotate", "left_deg": 10}])
        self.assertTrue(res.ok, res.reply)
        self.assertLessEqual(abs(wrap180(gs.yaw_deg - (-175.0))), 2.0, f"yaw={gs.yaw_deg}")
        self.assertEqual(gs.cmd_turn, 0)
        turns = [t for _thr, t in gs.drive_log]
        self.assertIn(-35, turns)
        self.assertIn(0, turns)
        self.assertNotIn(-55, turns)

        # 2. 0~360° 传感器起点 5° 右转 10° -> 越过 0°/360° 收敛到 355° ± 2°
        gs360, ex360 = self._mk_rot(dict(yaw_deg=5.0, yaw_left_sign=1, rate_dps_per_100=90.0, wrap_mode="0_360"), lim, rotate_settle_s=0.04)
        res360 = ex360.execute_steps([{"op": "rotate", "right_deg": 10}])
        self.assertTrue(res360.ok, res360.reply)
        self.assertLessEqual(abs(wrap180(gs360.yaw_deg - 355.0)), 2.0, f"yaw={gs360.yaw_deg}")
        self.assertEqual(gs360.cmd_turn, 0)

    def test_pulse_trim_stiction_boost_convergence(self) -> None:
        lim = VoiceLimits(yaw_left_sign=-1, rotate_tol_deg=2.5, rotate_pulse_min_turn=35, rotate_spot_turn=45, rotate_pulse_ms=100)
        gs, ex = self._mk_rot(dict(yaw_deg=0.0, yaw_left_sign=-1, rate_dps_per_100=70.0, stiction_turn=45), lim, rotate_settle_s=0.03, rotate_no_progress_s=1.5)
        res = ex.execute_steps([{"op": "rotate", "right_deg": 10}])
        self.assertTrue(res.ok, res.reply)
        self.assertEqual(res.status, "done")
        self.assertLessEqual(abs(wrap180(gs.yaw_deg - 10.0)), 2.5, f"yaw={gs.yaw_deg}")
        self.assertEqual(gs.cmd_turn, 0)
        nonzero_turns = [t for _thr, t in gs.drive_log if t != 0]
        self.assertGreaterEqual(nonzero_turns[0], 35)
        self.assertGreater(max(nonzero_turns), 35, f"应逐步加力突破静摩擦: {nonzero_turns}")
        self.assertGreaterEqual(max(nonzero_turns), 45)
        self.assertLessEqual(max(nonzero_turns), lim.max_turn)
        self.assertTrue(any("[VOICE/rotate]" in m and "yaw " in m for _lv, m in gs.logs))

    def test_pulse_trim_overshoot_zero_crossing_damping_convergence(self) -> None:
        lim = VoiceLimits(yaw_left_sign=-1, rotate_tol_deg=2.0, rotate_loose_tol_deg=5.0, rotate_pulse_min_turn=35, rotate_spot_turn=45, rotate_pulse_ms=110)
        gs, ex = self._mk_rot(dict(yaw_deg=0.0, yaw_left_sign=-1, rate_dps_per_100=120.0, coast_deg_per_100=36.0), lim, rotate_settle_s=0.03, rotate_no_progress_s=1.5)
        res = ex.execute_steps([{"op": "rotate", "right_deg": 10}])
        self.assertTrue(res.ok, res.reply)
        self.assertEqual(res.status, "done")
        self.assertLessEqual(abs(wrap180(gs.yaw_deg - 10.0)), 5.0, f"yaw={gs.yaw_deg}")
        self.assertEqual(gs.cmd_turn, 0)
        nonzero_turns = [t for _thr, t in gs.drive_log if t != 0]
        self.assertTrue(any(t > 0 for t in nonzero_turns) and any(t < 0 for t in nonzero_turns), f"turns={nonzero_turns}")
        self.assertLess(min(abs(t) for t in nonzero_turns), 35, f"过零后应缩小 turn 阻尼: {nonzero_turns}")

        lim_damp = VoiceLimits(yaw_left_sign=-1, rotate_tol_deg=1.5, rotate_loose_tol_deg=5.0, rotate_pulse_min_turn=35, rotate_pulse_ms=60)
        gs_damp, ex_damp = self._mk_rot(dict(yaw_deg=0.0, yaw_left_sign=-1, fixed_pulse_step_deg=8.0), lim_damp, rotate_settle_s=0.03, rotate_max_pulses=10)
        res_damp = ex_damp.execute_steps([{"op": "rotate", "right_deg": 4}])
        self.assertTrue(res_damp.ok, res_damp.reply)
        self.assertEqual(res_damp.status, "done")
        self.assertIn("过零阻尼收口", res_damp.reply)
        self.assertIn("实测残差", res_damp.reply)
        self.assertEqual(gs_damp.cmd_turn, 0)
        damp_turns = [t for _thr, t in gs_damp.drive_log if t != 0]
        self.assertEqual(len(damp_turns), 1, f"过零已落入±5°不应再反打抖动: {damp_turns}")

    def test_pulse_trim_unconverged_distinguishes_underturn_oscillation_and_loose_ok(self) -> None:
        lim = VoiceLimits(yaw_left_sign=-1, rotate_tol_deg=2.0, rotate_loose_tol_deg=5.0, rotate_pulse_min_turn=35, rotate_pulse_ms=60)
        gs_under, ex_under = self._mk_rot(dict(yaw_deg=-60.0, yaw_left_sign=-1, fixed_pulse_step_deg=1.5), lim, rotate_settle_s=0.03, rotate_max_pulses=4, rotate_no_progress_s=2.0)
        r_under = ex_under.execute_steps([{"op": "rotate", "right_deg": 15}])
        self.assertFalse(r_under.ok)
        self.assertEqual(r_under.status, "aborted")
        for kw in ("未收敛/欠转", "推进不足", "未过零", "yaw -60.0°→", "参数(", "末4拍["):
            self.assertIn(kw, r_under.reply)
        self.assertNotIn("过零震荡", r_under.reply)
        self.assertEqual(gs_under.cmd_turn, 0)

        gs_osc, ex_osc = self._mk_rot(dict(yaw_deg=0.0, yaw_left_sign=-1, fixed_pulse_step_deg=14.0), lim, rotate_settle_s=0.03, rotate_max_pulses=10, rotate_no_progress_s=2.0)
        r_osc = ex_osc.execute_steps([{"op": "rotate", "right_deg": 7}])
        self.assertFalse(r_osc.ok)
        self.assertEqual(r_osc.status, "aborted")
        for kw in ("过零震荡", "提前止振", "yaw +0.0°→", "参数(", "末2拍["):
            self.assertIn(kw, r_osc.reply)
        self.assertNotIn("欠转", r_osc.reply)
        self.assertEqual(gs_osc.cmd_turn, 0)
        self.assertEqual(len([t for _thr, t in gs_osc.drive_log if t != 0]), 2)

        gs_ok, ex_ok = self._mk_rot(dict(yaw_deg=-35.0, yaw_left_sign=-1, fixed_pulse_step_deg=1.5), lim, rotate_settle_s=0.03, rotate_max_pulses=4, rotate_no_progress_s=2.0)
        r_ok = ex_ok.execute_steps([{"op": "rotate", "right_deg": 10}])
        self.assertTrue(r_ok.ok, r_ok.reply)
        self.assertEqual(r_ok.status, "done")
        self.assertIn("实测残差+4.0°", r_ok.reply)
        self.assertIn("收口", r_ok.reply)
        self.assertTrue(any("末4拍[" in m for _lv, m in gs_ok.logs))
        self.assertEqual(gs_ok.cmd_turn, 0)

    def test_rotate_stm32_slew_limit_no_left_right_oscillation(self) -> None:
        # 复现实车 akeman 固件物理特性：50ms 编码器速度环 + SlewLimit=25 + SetDrive(0,0) 清零 + 10Hz 遥测 + 静摩擦死区(<=25% PWM 不动)
        vc = _VClock()

        class _STM32AkemanPlant(_FakeRotateGS):
            def __init__(self) -> None:
                super().__init__(yaw_deg=0.0, yaw_left_sign=-1, rate_dps_per_100=180.0, clock=vc.now)
                self._pwm = 0.0
                self._next_enc = self._clock() + 0.05
                self._next_tel = self._clock()
                self._pub_yaw = 0.0
                self._pub_rx = 1

            def _step_plant_locked(self) -> None:
                now = self._clock()
                dt = max(0.0, now - self._last_mono)
                self._last_mono = now
                if self.cmd_turn == 0:
                    self._pwm = 0.0
                else:
                    # 每 50ms 推进一次 SlewLimit=25 速度环斜坡
                    while now >= self._next_enc:
                        self._next_enc += 0.05
                        target_pwm = max(-100.0, min(100.0, self.cmd_turn * 1.6))
                        delta = max(-25.0, min(25.0, target_pwm - self._pwm))
                        self._pwm += delta
                # 静摩擦死区：|pwm| <= 26% 推不动；突破后按闭环目标转速转动
                if abs(self._pwm) > 26.0 and self.cmd_turn != 0:
                    eff = (self.cmd_turn / 100.0) * (min(1.0, abs(self._pwm) / 50.0))
                    self.yaw_deg = self._wrap(self.yaw_deg - self.yaw_left_sign * eff * self.rate_dps_per_100 * dt)
                if now >= self._next_tel:
                    while now >= self._next_tel:
                        self._next_tel += 0.08
                        self._pub_rx += 1
                    self._pub_yaw = self.yaw_deg

            def set_drive_target(self, throttle: int, turn: int) -> None:
                with self._lock:
                    self._step_plant_locked()
                    prev_t = self.cmd_turn
                    self.cmd_throttle = int(throttle)
                    self.cmd_turn = int(turn)
                    if prev_t != 0 and self.cmd_turn == 0:
                        # 模拟电机停机惯性滑行 2.5°
                        sign = 1 if prev_t > 0 else -1
                        self.yaw_deg = self._wrap(self.yaw_deg - self.yaw_left_sign * sign * 2.5)
                        self._pwm = 0.0
                    self.drive_log.append((int(throttle), int(turn)))

            def snapshot(self) -> Dict[str, Any]:
                with self._lock:
                    self._step_plant_locked()
                    self.rx_count = self._pub_rx
                    return _make_snap(
                        connected=self.connected, is_udp=False, agent=None, fw_caps=self.fw_caps,
                        uart_drive=self.uart_drive, telemetry_rx_count=self._pub_rx,
                        telemetry_age_s=0.02, cmd_throttle=self.cmd_throttle, cmd_turn=self.cmd_turn,
                        telemetry={"mode": self.mode, "armed": self.armed, "failsafe": self.failsafe, "yaw_deg": round(self._pub_yaw, 2)},
                    )

        gs = _STM32AkemanPlant()
        ex = StepExecutor(gs, limits=VoiceLimits(), slice_s=0.02, rotate_settle_s=0.10, rotate_no_progress_s=2.0, clock=vc.now, sleep=vc.sleep)
        res = ex.execute_steps([{"op": "rotate", "right_deg": 30}])
        self.assertTrue(res.ok, res.reply)
        self.assertLessEqual(abs(wrap180(gs.yaw_deg - 30.0)), 5.0, f"yaw={gs.yaw_deg}, reply={res.reply}")
        # 统计方向翻转次数（正->负 或 负->正），验证绝不出现左右连续抖动
        signs = [1 if t > 0 else -1 for _thr, t in gs.drive_log if t != 0]
        reversals = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
        self.assertLessEqual(reversals, 1, f"不应出现左右反复抖动: reversals={reversals}, signs={signs}")
        self.assertEqual(gs.cmd_turn, 0)

    def test_yaw_left_sign_positive_negative_and_mismatch_abort(self) -> None:
        lim_neg = VoiceLimits(yaw_left_sign=-1, rotate_tol_deg=2.0, rotate_pulse_min_turn=35, rotate_spot_turn=45, rotate_pulse_ms=90)
        gs_neg, ex_neg = self._mk_rot(dict(yaw_deg=0.0, yaw_left_sign=-1, rate_dps_per_100=120.0), lim_neg, rotate_settle_s=0.04)
        for step, target in (({"op": "rotate", "left_deg": 10}, -10.0), ({"op": "rotate", "right_deg": 30}, 20.0)):
            r = ex_neg.execute_steps([step])
            self.assertTrue(r.ok, r.reply)
            self.assertLessEqual(abs(wrap180(gs_neg.yaw_deg - target)), 2.0, f"yaw={gs_neg.yaw_deg}")
        self.assertEqual(gs_neg.cmd_turn, 0)

        gs_flip, ex_flip = self._mk_rot(dict(yaw_deg=0.0, yaw_left_sign=-1, rate_dps_per_100=180.0), VoiceLimits(yaw_left_sign=1), rotate_settle_s=0.03)
        r_flip = ex_flip.execute_steps([{"op": "rotate", "left_deg": 30}])
        self.assertFalse(r_flip.ok)
        self.assertEqual(r_flip.status, "aborted")
        self.assertIn("--yaw-left-sign", r_flip.reply)
        self.assertEqual(gs_flip.cmd_turn, 0)

        self.assertEqual(voice_cli.build_parser().parse_args(["--dry-run"]).yaw_left_sign, -1)
        self.assertEqual(voice_cli.build_parser().parse_args(["--dry-run", "--yaw-left-sign", "1"]).yaw_left_sign, 1)

    def test_rotate_guardrails_no_progress_timeout_stale_imu_cancel_and_failsafe(self) -> None:
        # 1~3. 卡轮无进展 / 硬超时 / 遥测断流
        for gs_kw, ex_kw, deg, kw in (
            (dict(yaw_deg=0.0, stuck=True), dict(rotate_no_progress_s=0.2, rotate_settle_s=0.04), 10, "无进展"),
            (dict(yaw_deg=0.0, rate_dps_per_100=40.0), dict(rotate_timeout_s=0.18, rotate_no_progress_s=2.0), 90, "超时"),
            (dict(yaw_deg=0.0, auto_advance_rx=False), dict(rotate_stale_s=0.12, rotate_no_progress_s=2.0), 30, "遥测断流"),
        ):
            g, ex = self._mk_rot(gs_kw, **ex_kw)
            r = ex.execute_steps([{"op": "rotate", "left_deg": deg}])
            self.assertFalse(r.ok)
            self.assertEqual(r.status, "aborted")
            self.assertIn(kw, r.reply)
            self.assertEqual(g.cmd_turn, 0)

        # 4. IMU 不可用（CAP_IMU=0 / imu_ok=False）
        for g_kw, kw in ((dict(fw_caps=AKEMAN_CAPS & ~proto.CAP_IMU), "CAP_IMU=0"), (dict(imu_ok=False), "imu_ok=False")):
            r = StepExecutor(_FakeRotateGS(**g_kw), slice_s=0.015).execute_steps([{"op": "rotate", "left_deg": 10}])
            self.assertFalse(r.ok)
            self.assertIn(kw, r.reply)

        # 5~6. 执行中 cancel_all() 与 failsafe 均立即归零中止
        for trigger, exp_status, exp_kw in (
            ("cancel", "cancelled", None),
            ("failsafe", "aborted", "故障保护"),
        ):
            g = _FakeRotateGS(yaw_deg=0.0, rate_dps_per_100=30.0)
            ex = StepExecutor(g, slice_s=0.015, rotate_no_progress_s=2.0)
            holder: List[Any] = []
            th = threading.Thread(target=lambda: holder.append(ex.execute_steps([{"op": "rotate", "right_deg": 180}])), daemon=True)
            th.start()
            self.assertTrue(_wait_cond(lambda: ex.running and g.cmd_turn != 0))
            if trigger == "cancel":
                ex.cancel_all()
            else:
                g.failsafe = True
            th.join(timeout=0.5)
            self.assertFalse(th.is_alive())
            self.assertEqual(holder[0].status, exp_status)
            if exp_kw:
                self.assertIn(exp_kw, holder[0].reply)
            self.assertEqual(g.cmd_turn, 0)

    def test_demo_car_client_closed_loop_rotate_end_to_end(self) -> None:
        gs, demo, vc = self._mk_vdemo("akeman", with_vision=True)
        try:
            self.assertEqual(demo.yaw_left_sign, -1)
            planner = _StubPlanner({})
            lim = VoiceLimits(rotate_tol_deg=2.0, rotate_pulse_min_turn=35, rotate_spot_turn=45, rotate_pulse_ms=110)
            self.assertEqual(lim.yaw_left_sign, -1)
            ctrl = VoiceController(gs, planner, limits=lim, auto_arm=True, slice_s=0.02, clock=vc.now, sleep=vc.sleep)

            r10 = ctrl.execute_text("原地左转10度")
            self.assertTrue(r10.ok, r10.reply)
            self.assertEqual(r10.source, "fastpath")
            self.assertEqual(len(planner.calls), 0)
            gs._drain_serial()
            self.assertEqual(gs.snapshot()["cmd_turn"], 0)
            self.assertLessEqual(abs(wrap180(gs.snapshot()["telemetry"]["yaw_deg"] - (-10.0))), 2.5)

            demo.set_imu_state(yaw_deg=-172.0)
            gs._drain_serial()
            self.assertLess(abs(gs.snapshot()["telemetry"]["yaw_deg"] - (-172.0)), 0.5)
            r30 = ctrl.execute_text("左转30度")
            self.assertTrue(r30.ok, r30.reply)
            self.assertEqual(r30.source, "fastpath")
            gs._drain_serial()
            self.assertLessEqual(abs(wrap180(gs.snapshot()["telemetry"]["yaw_deg"] - 158.0)), 2.5)
            self.assertEqual(gs.snapshot()["cmd_turn"], 0)

            demo.set_imu_state(ok=False)
            gs._drain_serial()
            self.assertFalse(gs.snapshot()["telemetry"]["imu_ok"])
            r_no_imu = ctrl.execute_text("右转30度")
            self.assertFalse(r_no_imu.ok)
            self.assertEqual(r_no_imu.status, "rejected")
            self.assertIn("imu_ok=False", r_no_imu.reply)
        finally:
            gs.close()

        gs_pos, _demo_pos, vc_pos = self._mk_vdemo("akeman", with_vision=False, yaw_left_sign=1)
        try:
            self.assertGreater(gs_pos.snapshot()["telemetry_rx_count"], 0)
            lim_pos = VoiceLimits(yaw_left_sign=1, rotate_tol_deg=2.0, rotate_pulse_min_turn=35, rotate_spot_turn=45, rotate_pulse_ms=110)
            ctrl_pos = VoiceController(gs_pos, _StubPlanner({}), limits=lim_pos, auto_arm=True, slice_s=0.02, clock=vc_pos.now, sleep=vc_pos.sleep)
            r_pos = ctrl_pos.execute_text("原地左转10度")
            self.assertTrue(r_pos.ok, r_pos.reply)
            gs_pos._drain_serial()
            self.assertLessEqual(abs(wrap180(gs_pos.snapshot()["telemetry"]["yaw_deg"] - 10.0)), 2.5)
        finally:
            gs_pos.close()


class Phase1V2ArchitectureTest(unittest.TestCase):
    """V2 Phase 1 专项单测：归一化、分句槽位、前置门控、统一主体守卫、决策 1-B/2-B/5-A 与离线预演。"""

    _base_snap = staticmethod(_make_snap)

    def test_normalizer_homophones_fillers_and_numbers(self) -> None:
        for raw_in, exp_norm in (
            ("嗯那个，声纳看左边吧！", "声呐看左边"),
            ("帮我重置追踪器", "复位跟踪器"),
            ("云太抬头二十度再左转三十度", "云台抬头20度再左转30度"),
            ("切阿克门", "切阿克曼"),
            ("差数模式", "差速模式"),
            ("巡线模式", "循迹模式"),
            ("避帐模式", "避障模式"),
            ("切奥夫博德", "切offboard"),
            ("倒车一秒半", "倒车1.5秒"),
            ("前进 1 秒半", "前进 1.5秒"),
            ("原地转半圈", "原地转180度"),
            ("嗯啊那个", ""),
        ):
            self.assertEqual(normalize_text(raw_in).norm, exp_norm, raw_in)
        p_empty = parse_rule_nlu("嗯啊那个")
        self.assertIsNotNone(p_empty)
        self.assertFalse(p_empty.ok)

    def test_stop_disambiguation_and_decision_5a_speed_reject(self) -> None:
        for s in ("停", "停下", "停一下", "暂停", "暂停一下"):
            p = parse_rule_nlu(s)
            self.assertTrue(p is not None and p.ok and p.steps == [{"op": "stop"}], s)
        p_wait = parse_rule_nlu("停两秒再往前走")
        self.assertTrue(p_wait is not None and p_wait.ok)
        self.assertEqual(p_wait.steps[0], {"op": "wait", "duration_s": 2.0})
        self.assertEqual(p_wait.steps[1]["op"], "drive")
        for sp in ("快一点", "慢一点"):
            p_sp = parse_rule_nlu(sp)
            self.assertTrue(p_sp is not None and not p_sp.ok and "速度档" in p_sp.reason, sp)

    def test_unified_subject_guards_and_decision_1b_llm_block(self) -> None:
        self.assertIn("gimbal", SUBJECT_REGISTRY)
        self.assertEqual(OP_DOMAIN["drive"], "chassis_motion")
        val, snap = SafetyValidator(), self._base_snap()
        for steps_in, raw_t, kw in (
            ([{"op": "drive", "throttle": 0, "turn": -45, "duration_s": 2.0}], "云台左转两秒", "误触底盘移动"),
            ([{"op": "rotate", "left_deg": 90}], "向左拐弯两秒", "时长"),
            ([{"op": "gimbal", "pitch": 50, "up": 20}], "云台抬头20度", "不能同时指定绝对值与相对微调"),
            ([{"op": "drive", "throttle": 35, "turn": 0, "duration_s": 1.0}, {"op": "rotate", "right_deg": 90}], "前进一秒然后左转90度", "拦截反向"),
        ):
            ok, _s, err, _c = val.validate(_plan(*steps_in), snap, raw_text=raw_t)
            self.assertFalse(ok, raw_t)
            self.assertIn(kw, err)

        p_gm_curve = parse_rule_nlu("云台抬头20度，然后向右拐弯两秒")
        self.assertIsNotNone(p_gm_curve)
        ok_gc, steps_gc, err_gc, _c = val.validate(p_gm_curve, snap, raw_text="云台抬头20度，然后向右拐弯两秒")
        self.assertTrue(ok_gc, err_gc)
        self.assertEqual((steps_gc[0]["op"], steps_gc[1]["op"]), ("gimbal", "drive"))
        self.assertGreater(steps_gc[1]["turn"], 0)

        snap_fs = self._base_snap(uart_drive=False, telemetry={"armed": False, "failsafe": True})
        unlock_step = {"op": "mode", "chassis_mode": "offboard", "clear_failsafe": True}
        self.assertFalse(val.validate(_plan(unlock_step, source="llm"), snap_fs, raw_text="确认安全清除故障并武装")[0])
        self.assertTrue(is_failsafe_unlock_phrase("确认安全清除故障并武装"))
        self.assertFalse(is_failsafe_unlock_phrase("清除故障"))
        ok_rule, steps_rule, err_rule, _c = val.validate(_plan(unlock_step, source="fastpath"), snap_fs, raw_text="确认安全清除故障并武装")
        self.assertTrue(ok_rule, err_rule)
        self.assertEqual(steps_rule[0]["chassis_mode"], "offboard")

    def test_state_gate_anti_false_positive_and_offline_dry_run_vision(self) -> None:
        # OwnerVision 不误杀含显式退权词的复合句
        snap_vis = self._base_snap(agent={"owner": "vision", "vision_mode": "track"})
        self.assertIsNotNone(check_pre_llm_gate("让小车往前蹭一下", snap_vis))
        self.assertIsNone(check_pre_llm_gate("别跟了，再往前蹭一下", snap_vis))

        # obstacle=True 拦截纯前进，不误杀含倒车/旋转的复合句
        snap_obs = self._base_snap(telemetry={"obstacle": True})
        self.assertIsNotNone(check_pre_llm_gate("让小车往前蹭一下", snap_obs))
        self.assertIsNone(check_pre_llm_gate("后退一秒再往前蹭一下", snap_obs))

        # 离线 --dry-run 支持视觉预演（模拟 UDP + agent 快照）
        buf = io.StringIO()
        with mock.patch("sys.stdout", buf):
            rc = voice_cli.main(["--dry-run", "--no-warmup", "--cmd", "开启视觉检测"])
        self.assertEqual(rc, 0)
        self.assertIn("[预演]", buf.getvalue())
        self.assertIn("仅检测", buf.getvalue())

    def test_decision_2b_start_ptt_does_not_interrupt_running_drive(self) -> None:
        gs, _demo = _make_demo_gs("akeman", with_vision=False)
        try:
            self.assertTrue(gs.enter_link_and_arm())
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["armed"]))
            rec = _FakeRecorder()
            ctrl = VoiceController(gs, _StubPlanner({}), recorder=rec, asr=_FakeASR(""), slice_s=0.02)

            holder: List[Any] = []
            th = threading.Thread(
                target=lambda: holder.append(ctrl.execute_text("往前走两秒")),
                daemon=True,
            )
            th.start()
            self.assertTrue(_wait_cond(lambda: ctrl.executor.running and gs.snapshot()["cmd_throttle"] > 0))
            # 决策 2-B：按下 PTT 不中断当前正在运行的 drive
            self.assertTrue(ctrl.start_ptt())
            time.sleep(0.08)
            self.assertTrue(ctrl.executor.running)
            self.assertGreater(gs.snapshot()["cmd_throttle"], 0)
            ctrl.abort_ptt()
            ctrl.cancel_all()
            th.join(timeout=0.5)
        finally:
            gs.close()


class Phase2V2CapabilitiesTest(unittest.TestCase):
    """V2 Phase 2 专项单测：只读 query、reset_yaw、短程上下文(15s TTL/强清空/5-A)、drive 断流与多步部分失败归因。"""

    _base_snap = staticmethod(_make_snap)

    def test_query_responder_all_topics_invalid_readings_and_battery_honesty(self) -> None:
        snap = self._base_snap()
        for topic, exp in (
            ("overview", "OFFBOARD"), ("mode", "OFFBOARD"), ("distance", "420mm"),
            ("gimbal", "俯仰 65°"), ("sonar", "90°（正前）"), ("imu", "+12.4°"),
            ("speed", "速度档 40"), ("link", "udp://192.168.1.50:9000"),
        ):
            self.assertIn(exp, QueryResponder.format(topic, snap), topic)
        bat_reply = QueryResponder.format("battery", snap)
        self.assertEqual(bat_reply, "当前固件遥测未接入电池电压检测，无法查询电量")
        self.assertFalse(any(ch.isdigit() for ch in bat_reply))

        snap_inv = self._base_snap(telemetry={
            "distance_mm": 0xFFFF, "ir_mask": 0x03,
            "pitch_deg": proto.ANGLE_INVALID, "gimbal_yaw_deg": proto.ANGLE_INVALID,
            "sonar_deg": proto.ANGLE_INVALID, "imu_ok": False,
        })
        for topic, exp in (
            ("distance", "无有效回波"), ("distance", "左右红外均触发"), ("gimbal", "无效读数"),
            ("sonar", "无效读数"), ("imu", "imu_ok=False"), ("overview", "无有效回波"),
        ):
            self.assertIn(exp, QueryResponder.format(topic, snap_inv), (topic, exp))

    def test_query_0ms_passthrough_in_all_locked_states_and_zero_writes(self) -> None:
        gs, demo = _make_demo_gs("akeman", with_vision=True)
        try:
            planner = _StubPlanner({})
            ctrl = VoiceController(gs, planner, auto_arm=False, slice_s=0.02)

            # 1. RC 未武装态查状态与电量：0 写帧，0 LLM
            tx0 = gs.snapshot()["stats"]["tx"]
            r_mode = ctrl.execute_text("现在什么模式")
            r_bat = ctrl.execute_text("电量多少")
            self.assertTrue(r_mode.ok and r_mode.source == "fastpath")
            self.assertIn("RC", r_mode.reply)
            self.assertTrue(r_bat.ok and "未接入电池" in r_bat.reply)
            self.assertEqual(gs.snapshot()["stats"]["tx"], tx0)
            self.assertEqual(planner.calls, [])

            # 2. Failsafe 锁存态放行只读查询
            self.assertTrue(ctrl.execute_text("急停").ok)
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["failsafe"]))
            tx1 = gs.snapshot()["stats"]["tx"]
            r_fs = ctrl.execute_text("前面离障碍物多远")
            self.assertTrue(r_fs.ok and r_fs.source == "fastpath")
            self.assertIn("1200mm", r_fs.reply)
            self.assertEqual(gs.snapshot()["stats"]["tx"], tx1)

            # 3. OwnerVision 接管态放行只读查询（先清 Failsafe 锁存，CE-2 修复后 Failsafe 态禁直开追踪）
            self.assertTrue(ctrl.execute_text("确认安全清除故障并武装").ok)
            self.assertTrue(_wait_cond(lambda: not gs.snapshot()["telemetry"]["failsafe"]))
            self.assertTrue(ctrl.execute_text("开启视觉追踪").ok)
            self.assertTrue(_wait_cond(lambda: (gs.snapshot().get("agent") or {}).get("owner") == "vision"))
            tx2 = gs.snapshot()["stats"]["tx"]
            r_vis = ctrl.execute_text("云台现在几度")
            self.assertTrue(r_vis.ok and "俯仰" in r_vis.reply)
            self.assertEqual(gs.snapshot()["stats"]["tx"], tx2)

            # 4. disconnected 状态放行只读查询
            gs.disconnect()
            r_disc_link = ctrl.execute_text("连上了吗")
            r_disc_bat = ctrl.execute_text("电量多少")
            r_disc_dist = ctrl.execute_text("前面多远")
            self.assertTrue(r_disc_link.ok and "未连接" in r_disc_link.reply)
            self.assertTrue(r_disc_bat.ok and "未接入电池" in r_disc_bat.reply)
            self.assertTrue(r_disc_dist.ok and "未连接" in r_disc_dist.reply)
            self.assertEqual(planner.calls, [])
        finally:
            gs.close()

    def test_reset_yaw_gates_and_demo_execution(self) -> None:
        val = SafetyValidator()
        plan = parse_rule_nlu("重置偏航角")
        self.assertIsNotNone(plan)
        self.assertEqual(plan.steps, [{"op": "reset_yaw"}])
        self.assertEqual(parse_rule_nlu("陀螺仪归零").steps, [{"op": "reset_yaw"}])
        self.assertEqual(parse_rule_nlu("偏航清零").steps, [{"op": "reset_yaw"}])

        for snap_kw, err_kw in (
            (dict(connected=False), None),
            (dict(agent={"owner": "vision", "vision_mode": "track"}), "别跟了"),
            (dict(fw_caps=AKEMAN_CAPS & ~proto.CAP_IMU), "CAP_IMU=0"),
            (dict(telemetry={"imu_ok": False}), "imu_ok=False"),
        ):
            ok, _s, err, _c = val.validate(plan, self._base_snap(**snap_kw), raw_text="重置偏航角")
            self.assertFalse(ok)
            if err_kw:
                self.assertIn(err_kw, err)

        # DemoCarClient 闭环调用 gs.reset_yaw() 将 yaw_deg 清零
        gs, demo = _make_demo_gs("akeman", with_vision=True)
        try:
            demo.set_imu_state(yaw_deg=42.5)
            self.assertTrue(_wait_cond(lambda: abs(gs.snapshot()["telemetry"]["yaw_deg"] - 42.5) < 1.0))
            ctrl = VoiceController(gs, _StubPlanner({}), slice_s=0.02)
            res = ctrl.execute_text("重置偏航角")
            self.assertTrue(res.ok, res.reply)
            self.assertTrue(_wait_cond(lambda: abs(gs.snapshot()["telemetry"]["yaw_deg"]) < 0.5))
        finally:
            gs.close()

    def test_short_term_context_ttl_clearing_and_whitelist_rules(self) -> None:
        now = [100.0]
        ctx = ShortTermContext(ttl_s=15.0, clock=lambda: now[0])
        snap = self._base_snap()
        val = SafetyValidator()

        # 1. gimbal 继承主体（“再高一点”免重复“云台”），且 15s 后过期自动清空
        ctx.record_execution([{"op": "gimbal", "pitch": 45, "yaw": 90}], raw_steps=[{"op": "gimbal", "up": 20}], snap=snap)
        p_up = ctx.resolve("再高一点", snap=snap)
        self.assertIsNotNone(p_up)
        self.assertEqual(p_up.context_subject, "gimbal")
        ok, steps, err, _c = val.validate(p_up, snap, raw_text="再高一点")
        self.assertTrue(ok, err)
        self.assertEqual(steps, [{"op": "gimbal", "pitch": 55, "yaw": 90}])

        # 同一条相对云台支持“再来一次”
        p_rep = ctx.resolve("再来一次", snap=snap)
        self.assertIsNotNone(p_rep)
        self.assertTrue(p_rep.ok)
        self.assertEqual(p_rep.steps, [{"op": "gimbal", "up": 20}])

        # 推进 15.1s -> TTL 过期自动清空
        now[0] += 15.1
        self.assertIsNone(ctx.resolve("再高一点", snap=snap))

        # 2. 决策 5-A：“快一点/慢一点”仅在上轮为 level 时生效
        ctx.record_execution([{"op": "drive", "throttle": 30, "turn": 0, "duration_s": 1.0}], snap=snap)
        self.assertIsNone(ctx.resolve("快一点", snap=snap))
        ctx.record_execution([{"op": "level", "level": 40}], snap=snap)
        p_fast = ctx.resolve("快一点", snap=snap)
        self.assertIsNotNone(p_fast)
        self.assertEqual(p_fast.steps, [{"op": "level", "delta": 10}])

        # 3. 安全重复黑名单：rotate 360° 禁止“再来一次”
        ctx.record_execution([{"op": "rotate", "right_deg": 360}], snap=snap)
        p_rep360 = ctx.resolve("再来一次", snap=snap)
        self.assertIsNotNone(p_rep360)
        self.assertFalse(p_rep360.ok)

        # 4. 反向微退仅限上轮前进 drive
        ctx.record_execution([{"op": "drive", "throttle": -25, "turn": 0, "duration_s": 1.0}], snap=snap)
        self.assertFalse(ctx.resolve("退回来", snap=snap).ok)
        ctx.record_execution([{"op": "drive", "throttle": 35, "turn": 0, "duration_s": 1.5}], snap=snap)
        p_back = ctx.resolve("退回来", snap=snap)
        self.assertTrue(p_back.ok)
        self.assertLess(p_back.steps[0]["throttle"], 0)

        # 5. 强安全清空：mode 切换 / failsafe / OwnerVision / disconnect / stop / disarm
        for label, bad_snap in (
            ("mode_switch", self._base_snap(telemetry={"mode": proto.MODE_RC})),
            ("failsafe", self._base_snap(telemetry={"failsafe": True})),
            ("owner_vision", self._base_snap(agent={"owner": "vision", "vision_mode": "track"})),
            ("disconnect", self._base_snap(connected=False)),
        ):
            ctx.record_execution([{"op": "level", "level": 40}], snap=snap)
            self.assertIsNotNone(ctx.get(), label)
            ctx.sync_state(bad_snap)
            self.assertIsNone(ctx.get(), f"{label} should clear context")

        for clr_op in ("stop", "disarm"):
            ctx.record_execution([{"op": "level", "level": 40}], snap=snap)
            ctx.record_execution([{"op": clr_op}], snap=snap)
            self.assertIsNone(ctx.get(), f"{clr_op} should clear context")

    def test_drive_stale_telemetry_timeout_and_multistep_partial_failure_attribution(self) -> None:
        # 1. _run_drive_step 遥测断流超时检测（drive_stale_s）
        class _StaleDriveGS:
            def __init__(self) -> None:
                self.zero_called = False
                self.rx_count = 5

            def set_drive_target(self, thr: int, trn: int) -> None:
                if thr == 0 and trn == 0:
                    self.zero_called = True

            def snapshot(self) -> Dict[str, Any]:
                return {
                    "connected": True,
                    "is_udp": False,
                    "uart_drive": True,
                    "telemetry_rx_count": self.rx_count,  # 固定不变模拟断流
                    "telemetry_age_s": 0.05,
                    "telemetry": {
                        "mode": proto.MODE_OFFBOARD,
                        "armed": True,
                        "failsafe": False,
                        "obstacle": False,
                    },
                }

        stale_gs = _StaleDriveGS()
        vc_stale = _VClock()
        exe = StepExecutor(stale_gs, slice_s=0.02, drive_stale_s=0.12, clock=vc_stale.now, sleep=vc_stale.sleep)
        res = exe.execute_steps([{"op": "drive", "throttle": 30, "turn": 0, "duration_s": 2.0}], source="fastpath")
        self.assertFalse(res.ok)
        self.assertEqual(res.status, "aborted")
        self.assertIn("遥测断流", res.reply)
        self.assertTrue(stale_gs.zero_called)

        # 2. 多步复合动作部分失败归因 + 无条件归零
        gs, demo = _make_demo_gs("akeman", with_vision=False)
        try:
            self.assertTrue(gs.enter_link_and_arm())
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["armed"]))
            # 第 1 步短 wait(0.18s) 期间注入障碍，第 2 步前进立即中止并带分步归因
            vc2 = _VClock()
            injected = [False]

            def _adv2(dt: float) -> None:
                if not injected[0] and vc2.t >= 0.06:
                    injected[0] = True
                    demo.set_obstacle_distance(150)
                demo.step(dt, emit_telemetry=True)
                gs._drain_serial()

            vc2._on_advance = _adv2
            exe2 = StepExecutor(gs, slice_s=0.02, clock=vc2.now, sleep=vc2.sleep)
            res2 = exe2.execute_steps(
                [
                    {"op": "wait", "duration_s": 0.18},
                    {"op": "drive", "throttle": 35, "turn": 0, "duration_s": 1.0},
                ],
                source="fastpath",
            )
            self.assertFalse(res2.ok)
            self.assertEqual(res2.status, "aborted")
            self.assertEqual(res2.executed_steps, 1)
            self.assertIn("已完成 1/2 步", res2.reply)
            self.assertIn("第 2 步中止", res2.reply)
            self.assertIn("前方遇障已停车", res2.reply)
            self.assertEqual(gs.snapshot()["cmd_throttle"], 0)
            self.assertEqual(gs.snapshot()["cmd_turn"], 0)
        finally:
            gs.close()

    def test_controller_cancel_all_aborts_inflight_planner_and_clears_context(self) -> None:
        gs, _demo = _make_demo_gs("akeman", with_vision=False)
        try:
            started = threading.Event()
            aborted = threading.Event()

            class _AbortableStubPlanner:
                def plan(self, text: str, *, state: Optional[Dict[str, Any]] = None, jpeg: bytes = b"") -> VoicePlan:
                    started.set()
                    aborted.wait(timeout=3.0)
                    raise RuntimeError("Ollama 请求已主动中止")

                def abort_inflight(self) -> int:
                    aborted.set()
                    return 1

            ctrl = VoiceController(gs, _AbortableStubPlanner(), slice_s=0.02)
            self.assertTrue(gs.enter_link_and_arm())
            self.assertTrue(_wait_cond(lambda: gs.snapshot()["telemetry"]["armed"]))
            self.assertTrue(ctrl.execute_text("速度档调到50").ok)
            self.assertIsNotNone(ctrl.context.get())

            ctrl.submit_text("让小车小心翼翼向前蹭一小段距离")
            self.assertTrue(started.wait(timeout=1.0))
            ctrl.cancel_all()
            self.assertTrue(aborted.is_set())
            self.assertIsNone(ctrl.context.get())
        finally:
            gs.close()

    def test_vision_subject_guard_blocks_chitchat_hallucination(self) -> None:
        val = SafetyValidator()
        snap = self._base_snap()
        ok, steps, err, _c = val.validate(
            VoicePlan(ok=True, steps=[{"op": "vision", "vision_mode": "stream"}], source="llm"),
            snap,
            raw_text="帮我写一首关于春天的五言绝句",
        )
        self.assertFalse(ok)
        self.assertEqual(steps, [])
        self.assertIn("拦截误触视觉", err)

    def test_gimbal_relative_direction_consistency_blocks_inverted_llm_output(self) -> None:
        val, snap = SafetyValidator(), self._base_snap()
        for step, raw_t, exp_ok, exp_val in (
            ({"op": "gimbal", "up": 10, "right": 10}, "云台朝右下方偏一点", False, ("向下", "拦截反向抬头")),
            ({"op": "gimbal", "down": 10, "left": 10}, "云台朝右下方偏一点", False, ("向右", "拦截反向左转")),
            ({"op": "gimbal", "down": 10, "right": 10}, "云台朝右下方偏一点", True, [{"op": "gimbal", "pitch": 75, "yaw": 100}]),
            ({"op": "gimbal", "up": 15}, "云台往上抬一下", True, [{"op": "gimbal", "pitch": 50, "yaw": 90}]),
            ({"op": "gimbal", "down": 15}, "云台往上抬一下", False, ("向上", "拦截反向低头")),
        ):
            ok, steps, err, _ = val.validate(_plan(step), snap, raw_text=raw_t)
            self.assertEqual(ok, exp_ok, err)
            if exp_ok:
                self.assertEqual(steps, exp_val)
            else:
                for kw in exp_val:
                    self.assertIn(kw, err)

    def test_stale_pipeline_does_not_record_context_after_cancel_all(self) -> None:
        gs, _demo = _make_demo_gs("akeman", with_vision=False)
        try:
            ctrl = VoiceController(gs, _StubPlanner({}), auto_arm=True, slice_s=0.02)
            entered = threading.Event()
            release = threading.Event()

            def _fake_exec(steps, **_kw):
                entered.set()
                release.wait(timeout=2.0)
                return ExecutionResult(ok=True, reply="done", status="done", steps=steps, executed_steps=len(steps))

            ctrl.executor.execute_steps = _fake_exec  # type: ignore[method-assign]
            th = threading.Thread(target=ctrl.execute_text, args=("速度档调到50",), daemon=True)
            th.start()
            self.assertTrue(entered.wait(timeout=1.0))

            # 在步骤即将返回 ok=True 前调用 cancel_all()，过期线程绝不可把旧动作回写进上下文
            ctrl.cancel_all()
            release.set()
            th.join(timeout=1.0)
            self.assertIsNone(ctrl.context.get())
        finally:
            gs.close()


class Phase3AudioGateWarmupFeedbackCLITest(unittest.TestCase):
    @staticmethod
    def _sine_pcm16(duration_s: float, *, amp: float = 0.25, freq_hz: float = 440.0, sr: int = 16000) -> bytes:
        n = int(round(sr * duration_s))
        vals = [int(round(32767.0 * amp * math.sin(2.0 * math.pi * freq_hz * i / sr))) for i in range(n)]
        return struct.pack(f"<{n}h", *vals)

    def test_audio_gate_rejects_short_silence_and_key_click_and_allows_bypass(self) -> None:
        gate = AudioGate()
        # 1. 时长 < 0.20s 拒答
        ok_short, msg_short, _ = gate.check(self._sine_pcm16(0.12, amp=0.3))
        self.assertFalse(ok_short)
        self.assertIn("录音过短", msg_short)

        # 2. 纯静音（peak < 0.015 且 rms < 0.004）拒答
        ok_sil, msg_sil, _ = gate.check(b"\x00\x00" * 4800)
        self.assertFalse(ok_sil)
        self.assertIn("未检测到有效人声", msg_sil)

        # 3. < 0.35s 且仅首尾 30ms 按键脉冲、主体静音 -> 咔哒声拒答
        sr = 16000
        edge = int(sr * 0.02)
        mid = int(sr * 0.24)  # 总长 0.28s < 0.35s
        click_samples = [12000] * edge + [0] * mid + [-12000] * edge
        click_pcm = struct.pack(f"<{len(click_samples)}h", *click_samples)
        ok_clk, msg_clk, _ = gate.check(click_pcm, sample_rate=sr)
        self.assertFalse(ok_clk)
        self.assertIn("咔哒声", msg_clk)

        # 4. 正常 0.30s 人声幅度通过门控
        ok_good, msg_good, samples = gate.check(self._sine_pcm16(0.30, amp=0.2))
        self.assertTrue(ok_good, msg_good)
        self.assertEqual(len(samples), 4800)

        # 5. transcribe_pcm16 触发 AudioGateError 且不加载识别器；min_rms=0 可旁路
        asr = LocalASR(model_dir="/tmp/nonexistent-sv-gate")
        with mock.patch.object(asr, "_ensure_recognizer") as mock_ensure:
            with self.assertRaises(AudioGateError) as ctx:
                asr.transcribe_pcm16(b"\x00\x00" * 4800)
            self.assertIn("未检测到有效人声", str(ctx.exception))
            mock_ensure.assert_not_called()

        ok_bypass, _, _ = AudioGate(min_rms=0.0).check(b"\x00\x00" * 4800)
        self.assertTrue(ok_bypass)

    def test_asr_warmup_silent_skip_and_parallel_controller_warmup(self) -> None:
        # 1. 缺依赖/模型时 LocalASR.warmup() 静默返回 None，绝不抛错
        asr_missing = LocalASR(model_dir="/tmp/nonexistent-sv-warmup")
        with mock.patch("importlib.util.find_spec", return_value=None):
            self.assertIsNone(asr_missing.warmup())

        # 2. VoiceController.start_warmup() 并行预热 Ollama 与 ASR
        gs, _demo = _make_demo_gs("akeman", with_vision=False)
        try:
            llm_done = threading.Event()
            asr_done = threading.Event()

            class _WarmPlanner:
                def plan(self, text: str, *, state=None, jpeg: bytes = b"") -> VoicePlan:
                    return VoicePlan(ok=False, steps=[], reason="stub", source="llm")

                def warmup(self) -> float:
                    llm_done.set()
                    return 12.0

            class _WarmASR:
                def warmup(self) -> float:
                    asr_done.set()
                    return 25.0

            ctrl = VoiceController(gs, _WarmPlanner(), asr=_WarmASR(), slice_s=0.02)
            ctrl.start_warmup()
            self.assertTrue(llm_done.wait(timeout=1.0))
            self.assertTrue(asr_done.wait(timeout=1.0))
            self.assertTrue(_wait_cond(lambda: ctrl.status_snapshot()["warmup_done"] and ctrl.status_snapshot()["asr_warmup_done"]))
        finally:
            gs.close()

    def test_feedback_wav_synthesis_degradation_and_restrained_tts_policy(self) -> None:
        # 1. 5 段内存 WAV 均为合法 16kHz 单声道 S16_LE
        for name in TONE_NAMES:
            wav_bytes = synthesize_tone_wav(name)
            with wave.open(io.BytesIO(wav_bytes), "rb") as wf:
                self.assertEqual(wf.getnchannels(), 1)
                self.assertEqual(wf.getsampwidth(), 2)
                self.assertEqual(wf.getframerate(), 16000)
                self.assertGreater(wf.getnframes(), 300)

        # 2. 单测/离屏环境默认静默降级为 noop
        fb_auto = AudioFeedback(beep_enabled=True, tts_enabled=True)
        self.assertEqual(fb_auto.beep_backend, "noop")
        self.assertEqual(fb_auto.tts_backend, "noop")
        fb_auto.close()

        # 3. 播音与 TTS 后端降级顺序：pw-play -> aplay -> noop；piper -> spd-say -> espeak-ng -> noop
        calls: List[List[str]] = []

        def _fake_run(cmd, **kw):
            calls.append(list(cmd))
            return types.SimpleNamespace(returncode=0, stdout=b"RIFFfakewav")

        with mock.patch("shutil.which", side_effect=lambda n: f"/usr/bin/{n}" if n in ("aplay", "spd-say") else None):
            fb = AudioFeedback(beep_enabled=True, tts_enabled=True, allow_headless=True, runner=_fake_run)
            try:
                self.assertEqual(fb.beep_backend, "aplay")
                self.assertEqual(fb.tts_backend, "spd-say")

                # 克制播报策略：普通动作完成仅响 done，不触发 TTS
                fb.notify_result(ExecutionResult(ok=True, reply="前进1s", status="done", steps=[{"op": "drive"}]))
                fb.flush()
                self.assertEqual(calls, [["/usr/bin/aplay", "-q", "-"]])

                # 只读 query 完成：响 done + 播报答案
                calls.clear()
                fb.notify_result(ExecutionResult(ok=True, reply="前方距离 420mm", status="done", steps=[{"op": "query", "topic": "distance"}]))
                fb.flush()
                self.assertEqual(calls, [["/usr/bin/aplay", "-q", "-"], ["/usr/bin/spd-say", "-l", "zh", "前方距离 420mm"]])

                # 拒答/中止：响 reject + 播报原因
                calls.clear()
                fb.notify_result(ExecutionResult(ok=False, reply="前方遇障已停车", status="aborted"))
                fb.flush()
                self.assertEqual(calls, [["/usr/bin/aplay", "-q", "-"], ["/usr/bin/spd-say", "-l", "zh", "前方遇障已停车"]])

                # 急停：仅响 estop，不触发 TTS
                calls.clear()
                fb.notify_result(ExecutionResult(ok=True, reply="急停", status="done", steps=[{"op": "stop"}]))
                fb.flush()
                self.assertEqual(calls, [["/usr/bin/aplay", "-q", "-"]])
            finally:
                fb.close()

        # 验证 pw-play 优先于 aplay，espeak-ng 兜底于 spd-say 缺失时
        with mock.patch("shutil.which", side_effect=lambda n: f"/usr/bin/{n}" if n in ("pw-play", "aplay", "espeak-ng") else None):
            fb2 = AudioFeedback(beep_enabled=True, tts_enabled=True, allow_headless=True, runner=_fake_run)
            try:
                self.assertEqual(fb2.beep_backend, "pw-play")
                self.assertEqual(fb2.tts_backend, "espeak-ng")
            finally:
                fb2.close()

        # 验证 piper 具备模型文件时优先于 spd-say
        with tempfile.TemporaryDirectory() as td:
            model_file = Path(td) / "zh.onnx"
            model_file.write_bytes(b"fake-piper")
            with mock.patch("shutil.which", side_effect=lambda n: f"/usr/bin/{n}" if n in ("pw-play", "piper", "spd-say") else None):
                fb3 = AudioFeedback(
                    beep_enabled=True,
                    tts_enabled=True,
                    piper_model=str(model_file),
                    allow_headless=True,
                    runner=_fake_run,
                )
                try:
                    self.assertEqual(fb3.tts_backend, "piper")
                finally:
                    fb3.close()

    def test_main_and_cli_args_and_cli_ctrl_c_cancels_running_step(self) -> None:
        # 1. main.py 参数默认值与显式覆盖
        m_def = desktop_main.build_parser().parse_args([])
        self.assertEqual(m_def.yaw_left_sign, -1)
        self.assertFalse(m_def.no_beep)
        self.assertFalse(m_def.tts)

        m_ov = desktop_main.build_parser().parse_args(["--yaw-left-sign", "1", "--no-beep", "--tts"])
        self.assertEqual(m_ov.yaw_left_sign, 1)
        self.assertTrue(m_ov.no_beep)
        self.assertTrue(m_ov.tts)

        # 2. voice_cli.py --no-beep / --tts / 定角微调参数 与运行中 Ctrl+C 仅取消当前步并回到提示符
        c_ov = voice_cli.build_parser().parse_args([
            "--dry-run", "--no-beep", "--tts", "--yaw-left-sign", "1",
            "--rotate-tol-deg", "3.5", "--rotate-pulse-turn", "42",
            "--rotate-pulse-ms", "150", "--rotate-spot-turn", "50",
        ])
        self.assertTrue(c_ov.no_beep)
        self.assertTrue(c_ov.tts)
        self.assertEqual(c_ov.yaw_left_sign, 1)
        self.assertEqual(c_ov.rotate_tol_deg, 3.5)
        self.assertEqual(c_ov.rotate_pulse_turn, 42)
        self.assertEqual(c_ov.rotate_pulse_ms, 150)
        self.assertEqual(c_ov.rotate_spot_turn, 50)

        cancel_calls: List[Dict[str, Any]] = []
        exec_calls: List[str] = []

        def _fake_exec(self_ctrl, line, **_kw):
            exec_calls.append(line)
            if len(exec_calls) == 1:
                raise KeyboardInterrupt()
            return ExecutionResult(ok=True, reply="状态正常", status="done", source="fastpath", steps=[{"op": "query"}])

        orig_cancel = VoiceController.cancel_all

        def _spy_cancel(self_ctrl, **kw):
            cancel_calls.append(kw)
            return orig_cancel(self_ctrl, **kw)

        inputs = iter(["原地转一圈", "现在什么状态", ":quit"])
        with (
            mock.patch("builtins.input", side_effect=lambda _p="": next(inputs)),
            mock.patch.object(VoiceController, "execute_text", _fake_exec),
            mock.patch.object(VoiceController, "cancel_all", _spy_cancel),
        ):
            rc = voice_cli.main(["--dry-run", "--no-warmup", "--no-beep"])
        self.assertEqual(rc, 0)
        self.assertEqual(exec_calls, ["原地转一圈", "现在什么状态"])
        self.assertTrue(any("Ctrl+C" in str(c.get("reason", "")) for c in cancel_calls))


if __name__ == "__main__":
    unittest.main()
