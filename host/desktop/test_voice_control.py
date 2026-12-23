"""host/desktop/test_voice_control.py — 语音/文本大模型控车引擎全量离线单测（0 网络、0 硬件、0 skipped）。"""

from __future__ import annotations

import io
import json
import sys
import threading
import time
import unittest
import urllib.error
from pathlib import Path
from typing import Any, Dict, List, Optional
from unittest import mock

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import protocol as proto  # noqa: E402
from ground_station import GroundStation  # noqa: E402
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


if __name__ == "__main__":
    unittest.main()
