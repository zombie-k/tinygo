"""host/desktop/test_voice_control.py — 语音/文本大模型控车引擎全量离线单测（0 网络、0 硬件、0 skipped）。"""

from __future__ import annotations

import io
import json
import os
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
import urllib.error
from pathlib import Path
from typing import Any, Dict, List, Optional
from unittest import mock

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import protocol as proto  # noqa: E402
import voice_cli  # noqa: E402
from ground_station import GroundStation  # noqa: E402
from voice.asr import (  # noqa: E402
    ASRError,
    DEFAULT_ASR_MODEL_DIR,
    ENV_ASR_MODEL_DIR,
    LocalASR,
    PTTRecorder,
    pcm16_to_float32,
    resolve_model_dir,
)
from voice.demo_client import AKEMAN_CAPS, ARCADE_CAPS, DemoCarClient  # noqa: E402
from voice.executor import SafetyValidator, StepExecutor, VoiceController  # noqa: E402
from voice.fastpath import match_fastpath  # noqa: E402
from voice.planner import OllamaPlanner  # noqa: E402
from voice.schema import (  # noqa: E402
    OLLAMA_JSON_SCHEMA,
    SYSTEM_PROMPT,
    VoiceLimits,
    VoicePlan,
    default_gimbal_center,
    format_steps_reply,
    scale_voice_limits,
)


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


def _make_demo_gs(car: str = "akeman", with_vision: bool = True) -> tuple[GroundStation, DemoCarClient]:
    gs = GroundStation()
    demo = DemoCarClient(car=car, with_vision=with_vision)
    gs.client = demo
    gs.connect_serial(f"demo://{car}", 115200)
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        snap = gs.snapshot()
        if snap["telemetry_rx_count"] > 0 and snap["fw_caps"] is not None:
            break
        time.sleep(0.02)
    return gs, demo


def _wait_cond(pred, timeout_s: float = 1.5) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.02)
    return bool(pred())


class FastPathTest(unittest.TestCase):
    def test_hard_and_soft_stop_words_hit_0ms(self) -> None:
        for text in ("停", "急停", "刹车", "别动", "站住", "快停", "停车", "停下来", "stop", "STOP!", "halt", "emergency stop"):
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertEqual(plan.source, "fastpath")
            self.assertEqual(plan.latency_ms, 0.0)
            self.assertEqual(plan.steps, [{"op": "stop"}])

    def test_disarm_and_stop_tracking_do_not_latch_stop(self) -> None:
        for text in ("别跟了", "撤防", "退出追踪", "停止追踪", "停止跟随", "解除武装", "disarm"):
            plan = match_fastpath(text)
            self.assertIsNotNone(plan, text)
            self.assertEqual(plan.source, "fastpath")
            self.assertEqual(plan.steps, [{"op": "disarm"}])

    def test_normal_and_compound_vision_commands_bypass_fastpath(self) -> None:
        for text in ("慢慢往前走两秒", "云台抬头20度", "声呐看左边", "开启视觉追踪", "别跟了，切到纯图传", "desktop"):
            self.assertIsNone(match_fastpath(text), text)


class SchemaAndValidatorTest(unittest.TestCase):
    def _base_snap(self, **ov) -> Dict[str, Any]:
        snap: Dict[str, Any] = {
            "connected": True,
            "is_udp": True,
            "fw_caps": AKEMAN_CAPS,
            "uart_drive": True,
            "cmd_throttle": 0,
            "cmd_turn": 0,
            "cmd_wheel_l": 0,
            "cmd_wheel_r": 0,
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
                "armed": True,
                "failsafe": False,
                "obstacle": False,
                "has_ext": True,
                "has_gimbal_yaw": True,
                "flags2": proto.FLAG2_HAS_GIMBAL_YAW | proto.FLAG2_STEER_ACKERMANN,
                "pwm_l": 0,
                "pwm_r": 0,
                "pitch_deg": 65,
                "gimbal_yaw_deg": 90,
                "sonar_deg": 90,
            },
        }
        for k, v in ov.items():
            if k == "telemetry":
                snap["telemetry"].update(v)
            elif k == "agent":
                snap["agent"].update(v)
            else:
                snap[k] = v
        return snap

    def test_schema_option_b_and_no_integer_bounds(self) -> None:
        self.assertEqual(OLLAMA_JSON_SCHEMA["required"], ["ok", "steps"])
        self.assertNotIn("reply", OLLAMA_JSON_SCHEMA["properties"])
        self.assertIn("reason", OLLAMA_JSON_SCHEMA["properties"])
        # 确保 GBNF 不包含 minimum/maximum 整数范围约束
        raw = json.dumps(OLLAMA_JSON_SCHEMA)
        self.assertNotIn('"minimum"', raw)
        self.assertNotIn('"maximum"', raw)
        self.assertIn("严禁输出 track_mode", SYSTEM_PROMPT)

    def test_indoor_hard_clamping_and_reverse_duration_cap(self) -> None:
        val = SafetyValidator()
        snap = self._base_snap()

        ok, steps, err, clamped = val.validate(
            VoicePlan(ok=True, steps=[{"op": "drive", "throttle": 95, "turn": 100, "duration_s": 8.0}]),
            snap,
        )
        self.assertTrue(ok, err)
        self.assertTrue(clamped)
        self.assertEqual(steps[0]["throttle"], 45)
        self.assertEqual(steps[0]["turn"], 80)
        self.assertEqual(steps[0]["duration_s"], 5.0)
        self.assertIn("已限幅", format_steps_reply(steps, clamped=clamped))

        # 倒车硬限幅：throttle >= -30 且 duration_s <= 2.0
        ok, steps, err, clamped = val.validate(
            VoicePlan(ok=True, steps=[{"op": "drive", "throttle": -80, "turn": -100, "duration_s": 4.5}]),
            snap,
        )
        self.assertTrue(ok, err)
        self.assertTrue(clamped)
        self.assertEqual(steps[0]["throttle"], -30)
        self.assertEqual(steps[0]["turn"], -80)
        self.assertEqual(steps[0]["duration_s"], 2.0)

        # 自定义上限覆盖
        val_custom = SafetyValidator(VoiceLimits(max_forward_throttle=35, max_reverse_throttle=20, max_turn=50))
        ok, steps, _err, clamped = val_custom.validate(
            VoicePlan(ok=True, steps=[{"op": "drive", "throttle": 40, "turn": -70, "duration_s": 1.0}]),
            snap,
        )
        self.assertTrue(ok)
        self.assertTrue(clamped)
        self.assertEqual((steps[0]["throttle"], steps[0]["turn"]), (35, -50))

    def test_max_steps_and_total_drive_duration_rejected(self) -> None:
        val = SafetyValidator()
        snap = self._base_snap()

        too_many = [{"op": "wait", "duration_s": 0.2}] * 6
        ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=too_many), snap)
        self.assertFalse(ok)
        self.assertIn("最多 5 步", err)

        too_long = [{"op": "drive", "throttle": 25, "turn": 0, "duration_s": 4.0}] * 3
        ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=too_long), snap)
        self.assertFalse(ok)
        self.assertIn("累计移动时长", err)

    def test_gimbal_reverse_pitch_and_yaw_polarity_plus_clamping(self) -> None:
        val = SafetyValidator()
        snap = self._base_snap(telemetry={"pitch_deg": 70, "gimbal_yaw_deg": 100})

        # 抬头 20° -> Pitch 减 20 = 50；左转 30° -> Yaw 减 30 = 70
        ok, steps, err, clamped = val.validate(
            VoicePlan(ok=True, steps=[{"op": "gimbal", "up": 20, "left": 30}]),
            snap,
        )
        self.assertTrue(ok, err)
        self.assertFalse(clamped)
        self.assertEqual(steps, [{"op": "gimbal", "pitch": 50, "yaw": 70}])

        # 低头 15° -> Pitch 加 15 = 85；右转 25° -> Yaw 加 25 = 125
        ok, steps, err, clamped = val.validate(
            VoicePlan(ok=True, steps=[{"op": "gimbal", "down": 15, "right": 25}]),
            snap,
        )
        self.assertTrue(ok, err)
        self.assertEqual(steps, [{"op": "gimbal", "pitch": 85, "yaw": 125}])

        # 越界钳位 [15, 175] / [10, 170]
        ok, steps, err, clamped = val.validate(
            VoicePlan(ok=True, steps=[{"op": "gimbal", "up": 200, "right": 200}]),
            snap,
        )
        self.assertTrue(ok, err)
        self.assertTrue(clamped)
        self.assertEqual(steps, [{"op": "gimbal", "pitch": 15, "yaw": 170}])

    def test_gimbal_default_center_by_car_type(self) -> None:
        self.assertEqual(default_gimbal_center(AKEMAN_CAPS), (65, 90))
        self.assertEqual(default_gimbal_center(ARCADE_CAPS), (80, 90))
        self.assertEqual(default_gimbal_center(None), (65, 90))

    def test_sonar_polarity_and_clamping(self) -> None:
        val = SafetyValidator()
        snap = self._base_snap()
        # 180=正左, 0=正右；越界钳位到 [0, 180]
        ok, steps, _e, clamped = val.validate(VoicePlan(ok=True, steps=[{"op": "sonar", "angle": 180}]), snap)
        self.assertTrue(ok)
        self.assertFalse(clamped)
        self.assertEqual(steps, [{"op": "sonar", "angle": 180}])

        ok, steps, _e, clamped = val.validate(VoicePlan(ok=True, steps=[{"op": "sonar", "angle": -20}]), snap)
        self.assertTrue(ok)
        self.assertTrue(clamped)
        self.assertEqual(steps, [{"op": "sonar", "angle": 0}])

    def test_unarmed_policy_option_a(self) -> None:
        val = SafetyValidator()
        snap_rc = self._base_snap(uart_drive=False, telemetry={"mode": proto.MODE_RC, "armed": False})
        plan = VoicePlan(ok=True, steps=[{"op": "drive", "throttle": 25, "turn": 0, "duration_s": 1.0}])

        # 默认 auto_arm=False 拒绝执行
        ok, _steps, err, _c = val.validate(plan, snap_rc, auto_arm=False)
        self.assertFalse(ok)
        self.assertIn("未武装", err)

        # auto_arm=True 允许并标记 auto_arm=True
        ok, steps, err, _c = val.validate(plan, snap_rc, auto_arm=True)
        self.assertTrue(ok, err)
        self.assertTrue(steps[0].get("auto_arm"))

    def test_owner_vision_arbitration_option_a(self) -> None:
        val = SafetyValidator()
        snap_vis = self._base_snap(agent={"owner": "vision", "vision_mode": "track"})

        # 直控命令全部拒绝
        for step in (
            {"op": "drive", "throttle": 25, "turn": 0, "duration_s": 1.0},
            {"op": "gimbal", "up": 15},
            {"op": "sonar", "angle": 180},
            {"op": "center", "target": "gimbal"},
            {"op": "steer", "strategy": "ar"},
            {"op": "level", "level": 50},
            {"op": "mode", "chassis_mode": "rc"},
        ):
            ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=[step]), snap_vis)
            self.assertFalse(ok, step)
            self.assertIn("别跟了", err)

        # stop / disarm / vision 切换允许直接抢占
        for step in (
            {"op": "stop"},
            {"op": "disarm"},
            {"op": "vision", "vision_mode": "stream"},
            {"op": "vision", "vision_mode": "detect"},
        ):
            ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=[step]), snap_vis)
            self.assertTrue(ok, f"{step}: {err}")

    def test_strip_unintended_track_mode_when_user_did_not_specify(self) -> None:
        val = SafetyValidator()
        snap = self._base_snap()
        llm_plan = VoicePlan(ok=True, steps=[{"op": "vision", "vision_mode": "track", "track_mode": "gimbal"}])

        # 未提及云台/级联/底盘 -> 必须剥离 track_mode
        ok, steps, err, _c = val.validate(llm_plan, snap, raw_text="开启视觉追踪模式")
        self.assertTrue(ok, err)
        self.assertEqual(steps, [{"op": "vision", "vision_mode": "track"}])
        self.assertNotIn("track_mode", steps[0])

        # 复合句含“云台抬头”+“开启视觉追踪”时，也不得因“云台”二字误保留 track_mode
        compound = VoicePlan(ok=True, steps=[
            {"op": "gimbal", "up": 20},
            {"op": "vision", "vision_mode": "track", "track_mode": "gimbal"},
        ])
        ok, steps, err, _c = val.validate(compound, snap, raw_text="云台抬头20度，然后开启视觉追踪")
        self.assertTrue(ok, err)
        self.assertEqual(steps[1], {"op": "vision", "vision_mode": "track"})
        self.assertNotIn("track_mode", steps[1])

        # 明确提及“底盘追踪” -> 保留 track_mode
        llm_chassis = VoicePlan(ok=True, steps=[{"op": "vision", "vision_mode": "track", "track_mode": "chassis"}])
        ok, steps, err, _c = val.validate(llm_chassis, snap, raw_text="切换到底盘追踪")
        self.assertTrue(ok, err)
        self.assertEqual(steps, [{"op": "vision", "vision_mode": "track", "track_mode": "chassis"}])

    def test_fw_caps_and_stationary_guard(self) -> None:
        val = SafetyValidator()
        # arcade 无 CAP_STEER_SERVO
        snap_arcade = self._base_snap(fw_caps=ARCADE_CAPS)
        ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=[{"op": "steer", "strategy": "ak"}]), snap_arcade)
        self.assertFalse(ok)
        self.assertIn("无前轮转向舵机", err)

        ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=[{"op": "center", "target": "steering"}]), snap_arcade)
        self.assertFalse(ok)
        self.assertIn("无前轮转向舵机", err)

        # akeman 行进中禁切转向策略
        snap_moving = self._base_snap(telemetry={"pwm_l": 30, "pwm_r": 30})
        ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=[{"op": "steer", "strategy": "ar"}]), snap_moving)
        self.assertFalse(ok)
        self.assertIn("静止", err)

        # 无云台时拒绝 gimbal
        snap_no_gm = self._base_snap(fw_caps=AKEMAN_CAPS & ~proto.CAP_GIMBAL)
        ok, _s, err, _c = val.validate(VoicePlan(ok=True, steps=[{"op": "gimbal", "up": 10}]), snap_no_gm)
        self.assertFalse(ok)
        self.assertIn("未装配二维云台", err)


class OllamaPlannerTest(unittest.TestCase):
    def test_planner_request_format_and_option_b_response(self) -> None:
        captured: Dict[str, Any] = {}

        class _FakeResp:
            def __init__(self, body: dict) -> None:
                self._data = json.dumps(body, ensure_ascii=False).encode("utf-8")

            def read(self) -> bytes:
                return self._data

            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        def _fake_urlopen(req, timeout=15.0):
            captured["url"] = req.full_url
            captured["timeout"] = timeout
            captured["payload"] = json.loads(req.data.decode("utf-8"))
            return _FakeResp({
                "message": {"content": json.dumps({"ok": True, "steps": [{"op": "sonar", "angle": 180}]})}
            })

        planner = OllamaPlanner(model="qwen2.5:3b", base_url="http://127.0.0.1:11434", timeout_s=8.0)
        with mock.patch("urllib.request.urlopen", side_effect=_fake_urlopen):
            plan = planner.plan("声呐看左边")

        self.assertEqual(captured["url"], "http://127.0.0.1:11434/api/chat")
        self.assertEqual(captured["timeout"], 8.0)
        self.assertEqual(captured["payload"]["model"], "qwen2.5:3b")
        self.assertFalse(captured["payload"]["stream"])
        self.assertEqual(captured["payload"]["keep_alive"], "30m")
        self.assertEqual(captured["payload"]["options"]["temperature"], 0)
        self.assertEqual(captured["payload"]["options"]["num_ctx"], 2048)
        self.assertEqual(captured["payload"]["format"], OLLAMA_JSON_SCHEMA)
        self.assertEqual(captured["payload"]["messages"][0]["content"], SYSTEM_PROMPT)

        self.assertTrue(plan.ok)
        self.assertEqual(plan.steps, [{"op": "sonar", "angle": 180}])
        self.assertEqual(plan.reason, "")

    def test_planner_error_and_reject_handling(self) -> None:
        planner = OllamaPlanner(base_url="http://127.0.0.1:11434")
        with mock.patch("urllib.request.urlopen", side_effect=urllib.error.URLError("refused")):
            with self.assertRaises(RuntimeError) as ctx:
                planner.plan("前进一秒")
        self.assertIn("无法连接 Ollama", str(ctx.exception))

        class _RejectResp:
            def read(self) -> bytes:
                return json.dumps({
                    "message": {"content": json.dumps({"ok": False, "steps": [], "reason": "仅支持小车控制"})}
                }).encode("utf-8")

            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        with mock.patch("urllib.request.urlopen", return_value=_RejectResp()):
            plan = planner.plan("今天天气怎么样")
        self.assertFalse(plan.ok)
        self.assertEqual(plan.reason, "仅支持小车控制")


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
            ctrl = VoiceController(gs, planner, auto_arm=False, slice_s=0.02)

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
            r_fwd = executor.execute_steps([{"op": "drive", "throttle": 25, "turn": 0, "duration_s": 0.5}])
            self.assertFalse(r_fwd.ok)
            self.assertIn("前方遇障", r_fwd.reply)

            r_rev = executor.execute_steps([{"op": "drive", "throttle": -25, "turn": 0, "duration_s": 0.2}])
            self.assertTrue(r_rev.ok, r_rev.reply)
            self.assertEqual(gs.snapshot()["cmd_throttle"], 0)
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
                asr.transcribe_pcm16(b"\x01\x02" * 1600)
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
                    asr_empty.transcribe_pcm16(b"\x01\x02" * 1600)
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
                text = asr.transcribe_pcm16(b"\x00\x01" * 1600, sample_rate=16000)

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
            ctrl._asr = _FakeASR("声呐看左边", delay_s=0.15)
            calls_before = len(planner.calls)
            self.assertTrue(ctrl.start_ptt())
            self.assertTrue(ctrl.stop_ptt_and_submit())
            ctrl.cancel_all(reason="急停取消")
            time.sleep(0.22)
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


if __name__ == "__main__":
    unittest.main()
