"""host/desktop/test_ui_offscreen.py — 零 Qt 门控矩阵 + 离屏 Qt 驾驶舱（Auto-Tune 急停恒可用 / 3 段语音条 / V 键 5 重防呆 / Relay v2 渲染）。"""
from __future__ import annotations

import os
import subprocess
import sys
import time
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import protocol as proto
import relay
from session import CarSession
from ui import gating, theme
from voice.controller import VoiceController
from voice.policy import VoicePlan


class ZeroQtGatingTest(unittest.TestCase):
    def test_gating_and_theme_have_zero_qt_dependency(self):
        code = (
            "import builtins, sys\n"
            f"sys.path.insert(0, {str(_HERE)!r})\n"
            "real = builtins.__import__\n"
            "def guard(name, *a, **kw):\n"
            "    if name.startswith(('PyQt', 'PySide')):\n"
            "        raise ImportError('blocked ' + name)\n"
            "    return real(name, *a, **kw)\n"
            "builtins.__import__ = guard\n"
            "import ui.theme, ui.gating\n"
            "assert ui.theme.DARK_QSS\n"
            "assert ui.gating.ui_control_matrix({'connected': False, 'autotune': {'running': True}})['stop'][0] is True\n"
        )
        res = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, res.stderr)

    def test_stop_enabled_during_autotune_and_joystick_reasons(self):
        # 1. 未连接 + 非 Auto-Tune：STOP 禁用，JoystickPad 原因="未连接"
        m_off = gating.ui_control_matrix({"connected": False, "autotune": {"running": False}})
        self.assertFalse(m_off["stop"][0])
        self.assertEqual(m_off["drive_disabled_reason"], "未连接")

        # 2. 未连接但离线 Auto-Tune 运行中：STOP 恒可用！
        m_at_off = gating.ui_control_matrix({"connected": False, "autotune": {"running": True}})
        self.assertTrue(m_at_off["stop"][0])

        # 3. 已连接 + Auto-Tune 运行中：STOP 恒可用！
        m_at_on = gating.ui_control_matrix({"connected": True, "autotune": {"running": True}, "telemetry": {}})
        self.assertTrue(m_at_on["stop"][0])
        self.assertIn("Auto-Tune", m_at_on["drive_disabled_reason"])

        # 4. 视觉追踪接管中：JoystickPad 原因区分“视觉追踪接管中”
        m_vis = gating.ui_control_matrix({
            "connected": True,
            "is_udp": True,
            "agent": {"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
            "telemetry": {"mode": proto.MODE_OFFBOARD, "armed": True},
        })
        self.assertTrue(m_vis["stop"][0])
        self.assertIn("视觉追踪接管中", m_vis["drive_disabled_reason"])

    def test_filter_keypoints_wave2_dict_format(self):
        face5 = [{"x": 10.0 + i * 5, "y": 20.0, "conf": 0.9} for i in range(5)]
        kind, pts = gating.filter_keypoints(face5, 640, 480)
        self.assertEqual(kind, "face5")
        self.assertEqual(len([p for p in pts if p is not None]), 5)

        coco17 = [{"x": 100.0, "y": 100.0, "conf": 0.8 if i % 2 == 0 else 0.1} for i in range(17)]
        kind17, pts17 = gating.filter_keypoints(coco17, 640, 480)
        self.assertEqual(kind17, "coco17")
        self.assertEqual(len([p for p in pts17 if p is not None]), 9)


class OffscreenQtCockpitTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        from ui.qt_compat import QtWidgets

        cls._app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(["test-cockpit"])

    def test_cockpit_window_idle_zero_repaint_and_autotune_stop_always_enabled(self):
        from ui.main_window import CockpitWindow

        sess = CarSession()
        ctrl = VoiceController(sess, None, beep_enabled=False)
        win = CockpitWindow(sess, voice_controller=ctrl)
        try:
            # 1. 断开静默态零空转重绘
            win.refresh_once(force=True)
            cnt0 = win._repaint_count
            for _ in range(5):
                win.refresh_once()
            self.assertEqual(win._repaint_count, cnt0)

            # 2. AkeMan 云台 Pitch 默认中位 75°
            self.assertEqual(win.drive_tab.sp_gm_p.value(), 75)
            self.assertEqual(win.drive_tab.pad.disabled_reason, "未连接")

            # 3. 连接 --demo 并启动 Auto-Tune：急停按钮恒可用且不崩溃、不断连
            sess.connect("demo://akeman")
            time.sleep(0.15)
            win.refresh_once()
            self.assertTrue(win.btn_stop.isEnabled())
            self.assertTrue(sess.start_autotune(duration_s=1.2))
            time.sleep(0.1)
            win.refresh_once()
            self.assertTrue(sess.snapshot()["autotune"]["running"])
            self.assertTrue(win.btn_stop.isEnabled())
            win._on_stop()
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and sess.snapshot()["autotune"]["running"]:
                time.sleep(0.02)
            self.assertFalse(sess.snapshot()["autotune"]["running"])
            self.assertTrue(sess.connected)
        finally:
            win.close()

    def test_vision_canvas_renders_wave2_meta_and_keypoints(self):
        from ui.qt_compat import QtCore, QtGui
        from ui.widgets import VisionCanvas

        img = QtGui.QImage(160, 120, QtGui.QImage.Format_RGB888)
        img.fill(QtGui.QColor("#1e293b"))
        buf = QtCore.QBuffer()
        buf.open(QtCore.QIODevice.WriteOnly)
        img.save(buf, "JPG")
        jpeg_bytes = bytes(buf.data())

        canvas = VisionCanvas()
        canvas.resize(320, 240)
        tel_raw = proto.encode_telemetry_payload(mode=proto.MODE_OFFBOARD, flags=proto.FLAG_ARMED, gimbal_pitch_deg=75, gimbal_yaw_deg=90)
        meta = {
            "ts_ms": 1,
            "owner": relay.OWNER_VISION,
            "vision": {
                "vision_mode": "track",
                "detector": "yolo26pose",
                "frame_w": 160,
                "frame_h": 120,
                "fps": 20.0,
                "infer_ms": 12.3,
                "boxes": [{
                    "x": 30, "y": 20, "w": 60, "h": 80, "score": 0.9,
                    "keypoints": [{"x": 50 + i, "y": 30 + i, "conf": 0.9} for i in range(17)],
                }],
                "decision": {
                    "state": "BLOCKED",
                    "mode": "cascade",
                    "has_selected": True,
                    "selected_index": 0,
                    "raw_selected": {"x": 30, "y": 20, "w": 60, "h": 80, "score": 0.9},
                    "selected": {"x": 32, "y": 20, "w": 58, "h": 80, "score": 0.9},
                    "block_reason": "sonar_obstacle",
                },
                "cmd": {"throttle": 0, "turn": 0, "pitch": 75, "yaw": 90},
            },
        }
        mf = relay.decode_media_frame(relay.encode_media_frame(meta, telemetry_bytes=tel_raw, jpeg=jpeg_bytes))
        assert mf is not None
        canvas.update_media(mf.meta, mf.jpeg)
        pm = canvas.grab()
        self.assertFalse(pm.isNull())

    def test_voice_bar_3_stage_trace_and_v_key_5_fold_safety(self):
        from ui.qt_compat import EV_KEY_PRESS, EV_KEY_RELEASE, KEY, NoModifier, Qt, QtGui
        from ui.voice_bar import VoiceBarPlugin

        class FakeRec:
            sample_rate = 16000
            max_duration_s = 10.0

            def __init__(self) -> None:
                self.starts = 0
                self.aborts = 0
                self.stops = 0

            def start(self):
                self.starts += 1
                return "fake"

            def stop(self):
                self.stops += 1
                return b""

            def abort(self):
                self.aborts += 1

        sess = CarSession()
        rec = FakeRec()
        ctrl = VoiceController(sess, None, recorder=rec, dry_run=True, beep_enabled=False)
        bar = VoiceBarPlugin(ctrl)
        try:
            # 1. 3 段管线追踪条更新（同音词纠偏 "声纳看左边" -> "声呐看左边"）
            ctrl.execute_text("声纳看左边")
            bar.refresh(window_active=True)
            self.assertIn("声纳看左边", bar.lbl_stage_in.text())
            self.assertIn("声呐看左边", bar.lbl_stage_in.text())
            self.assertIn("[RULE 0ms]", bar.lbl_stage_route.text())
            self.assertIn("声呐→180°", bar.lbl_stage_exec.text())

            # 2. V 键 5 重防呆：
            # (a) 输入框聚焦时绝不触发 PTT
            ev_press = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier)
            self.assertFalse(bar.handle_v_key(ev_press, in_input=True))
            self.assertEqual(rec.starts, 0)

            # (b) 带修饰键（Ctrl+V）绝不触发 PTT
            ctrl_mod = getattr(Qt, "ControlModifier", None) or Qt.KeyboardModifier.ControlModifier
            ev_ctrl = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], ctrl_mod)
            self.assertFalse(bar.handle_v_key(ev_ctrl, in_input=False))
            self.assertEqual(rec.starts, 0)

            # (c) 正常按下 V 开始录音；自动连发不重复启动
            self.assertTrue(bar.handle_v_key(ev_press, in_input=False))
            self.assertEqual(rec.starts, 1)
            self.assertTrue(bar.ptt_key_down)
            ev_rep = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier, "", True)
            self.assertTrue(bar.handle_v_key(ev_rep, in_input=False))
            self.assertEqual(rec.starts, 1)

            # (d) 窗口失活立即中止 PTT 录音
            bar.handle_focus_or_deactivate(None, window_active=False)
            self.assertFalse(bar.ptt_key_down)
            self.assertGreaterEqual(rec.aborts, 1)

            # (e) 正常按下并松开 V 触发 stop_ptt_and_submit
            self.assertTrue(bar.handle_v_key(ev_press, in_input=False))
            ev_rel = QtGui.QKeyEvent(EV_KEY_RELEASE, KEY["Key_V"], NoModifier)
            self.assertTrue(bar.handle_v_key(ev_rel, in_input=False))
            self.assertFalse(bar.ptt_key_down)
            self.assertEqual(rec.stops, 1)
        finally:
            ctrl.cancel_all()
            ctrl.feedback.close()
            sess.close()


if __name__ == "__main__":
    unittest.main()
