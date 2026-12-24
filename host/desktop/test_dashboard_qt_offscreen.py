"""host/desktop/dashboard_qt.py 离屏 Qt 回归测试（无 Qt 绑定环境自动 skip）。"""
from __future__ import annotations

import os
import sys
import unittest
from pathlib import Path
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

try:
    import dashboard_qt
    import main as desktop_main
    import protocol as proto
    from ground_station import GroundStation
    from ui.qt_compat import (
        EV_KEY_PRESS, EV_KEY_RELEASE, EV_WINDOW_DEACTIVATE,
        KEY, NoModifier, Qt, QtCore, QtGui, QtWidgets,
    )
    _HAS_QT = True
except (ImportError, SystemExit):
    _HAS_QT = False


class _BrokenSettings:
    """模拟损坏/不可写的 QSettings，验证主窗口启动与刷新不崩溃。"""

    def value(self, _key, default=""):
        return ["corrupt-non-string"]

    def setValue(self, _key, _val):
        raise OSError("read-only config dir")


@unittest.skipUnless(_HAS_QT, "PySide6/PyQt5 unavailable")
class DashboardQtOffscreenTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self) -> None:
        self.gs = GroundStation()
        self._sent = []
        self._connected = True
        self.gs.port = "/dev/ttyUSB0"
        self.gs.fw_caps = 0x01FF
        self._patches = [
            mock.patch.object(
                type(self.gs.client),
                "connected",
                new_callable=mock.PropertyMock,
                side_effect=lambda: self._connected,
            ),
            mock.patch.object(
                self.gs.client,
                "send",
                side_effect=lambda dev, cmd, payload=b"": (self._sent.append((dev, cmd, payload)), len(self._sent))[1],
            ),
        ]
        for p in self._patches:
            p.start()
        self.win = dashboard_qt.QtGroundStationWindow(
            self.gs,
            persist_settings=True,
            settings=_BrokenSettings(),
        )
        # 停掉定时器和后台工作线程，便于确定性检查入队闭包与刷新逻辑
        self.win._timer.stop()
        self.win._flush_timer.stop()
        self.win._cmd_stop.set()
        self.win._cmd_worker.join(timeout=0.5)

    def tearDown(self) -> None:
        self.win.close()
        self._app.processEvents()
        for p in reversed(self._patches):
            p.stop()

    def _make_snap(self, tel_ov=None, **kw):
        snap = self.gs.snapshot()
        snap["connected"] = True
        snap["fw_caps"] = 0x01FF
        snap["telemetry"]["has_ext"] = True
        snap["telemetry"]["flags2"] = proto.FLAG2_STEER_ACKERMANN | proto.FLAG2_HAS_GIMBAL_YAW
        snap["telemetry"]["pwm_l"] = 0
        snap["telemetry"]["pwm_r"] = 0
        if tel_ov:
            snap["telemetry"].update(tel_ov)
        snap.update(kw)
        return snap

    def test_scheme_a_topbar_and_offboard_mode_button_uses_enter_link_and_arm(self) -> None:
        self.assertFalse(hasattr(self.win, "btn_arm"))
        self.assertTrue(hasattr(self.win, "btn_link"))
        self.assertTrue(hasattr(self.win, "btn_disarm"))
        self.assertTrue(hasattr(self.win, "btn_stop"))
        self.assertTrue(hasattr(self.win, "btn_ping"))

        queued = []
        self.win._safe = lambda fn, urgent=False: queued.append(fn)
        called = []
        self.gs.enter_link_and_arm = lambda: called.append("enter_link_and_arm")
        self.gs.set_mode = lambda m: called.append(("set_mode", m))

        self.win._refresh()
        self.win._mode_btns[3].click()
        self.assertEqual(len(queued), 1)
        queued[0]()
        self.assertEqual(called, ["enter_link_and_arm"])

    def test_closures_capture_scalars_not_qt_widgets(self) -> None:
        captured = []
        self.win._safe = lambda fn, urgent=False: captured.append(fn)
        self.win._queue = lambda key, fn: captured.append((key, fn))

        calls = []
        self.gs.set_gimbal_angle = lambda p, y: calls.append(("gimbal", p, y))
        self.gs.set_steering_pulse = lambda us: calls.append(("pulse", us))
        self.gs.set_max_pulses = lambda l, r: calls.append(("mp", l, r))
        self.gs.set_speed_pid = lambda kp, ki, kd: calls.append(("spid", kp, ki, kd))
        self.gs.set_agent_vision = lambda **kw: calls.append(("vis", kw))

        # 1. 设值并触发槽函数
        self.win.sp_gm_p.setValue(75)
        self.win.sp_gm_y.setValue(115)
        self.win.sp_pulse.setValue(1620)
        self.win.sp_mpl.setValue(410)
        self.win.sp_mpr.setValue(395)
        self.win.sp_skp.setValue(220)
        self.win.sp_ski.setValue(60)
        self.win.sp_skd.setValue(10)
        self.win.cmb_tmode.setCurrentText("cascade")
        self.win.sp_ykp.setValue(77.5)

        captured.clear()
        self.win.sp_gm_p.setValue(76)
        self.win.btn_pid_speed.click()
        self.win.btn_apply_vis.click()

        # 2. 在后台闭包执行前大幅篡改所有控件，验证闭包已提前捕获旧标量值（不跨线程读 Qt 控件）
        to_run = list(captured)
        self.win.sp_gm_p.setValue(10)
        self.win.sp_gm_y.setValue(10)
        self.win.sp_skp.setValue(999)
        self.win.sp_ski.setValue(888)
        self.win.sp_skd.setValue(777)
        self.win.cmb_tmode.setCurrentText("gimbal")
        self.win.sp_ykp.setValue(1.0)

        for item in to_run:
            fn = item[1] if isinstance(item, tuple) else item
            fn()

        self.assertIn(("gimbal", 76, 115), calls)
        # btn_pid_speed 在构造时绑定了真实 self.gs.set_speed_pid，直接验证 gs.speed_pid 收到的是旧标量 [220, 60, 10]
        self.assertEqual(self.gs.speed_pid, [220, 60, 10])
        vis_calls = [c[1] for c in calls if c[0] == "vis"]
        self.assertEqual(len(vis_calls), 1)
        self.assertEqual(vis_calls[0]["track_mode"], "cascade")
        self.assertAlmostEqual(vis_calls[0]["yaw_kp"], 77.5)

    def test_wasd_key_release_not_stuck_when_focus_enters_input(self) -> None:
        sent = []
        self.win._apply_drive = lambda trn, thr, immediate=False: sent.append((trn, thr, immediate))
        self.win.isActiveWindow = lambda: True

        # 1. 按下 W
        self.win._keys.add("fwd")
        # 2. 焦点切入 QSpinBox：_on_focus_changed 应立即清键归零
        self.win._on_focus_changed(self.win.pad, self.win.sp_kb)
        self.assertEqual(self.win._keys, set())
        self.assertEqual(sent[-1], (0, 0, True))

        # 3. 即使焦点已在 QSpinBox 且 _keys 非空，KeyRelease(W) 也必须被捕获并归零
        sent.clear()
        self.win._keys.add("fwd")
        self.win.sp_kb.setFocus()
        self._app.processEvents()
        orig_focus = QtWidgets.QApplication.focusWidget
        QtWidgets.QApplication.focusWidget = staticmethod(lambda: self.win.sp_kb)
        try:
            ev = QtGui.QKeyEvent(EV_KEY_RELEASE, KEY["Key_W"], Qt.NoModifier)
            handled = self.win.eventFilter(self.win.sp_kb, ev)
        finally:
            QtWidgets.QApplication.focusWidget = orig_focus
        self.assertTrue(handled)
        self.assertEqual(self.win._keys, set())
        self.assertEqual(sent[-1], (0, 0, True))

    def test_owner_vision_locks_writes_but_keeps_disarm_stop_ping_enabled(self) -> None:
        snap = self._make_snap(
            {"failsafe": True, "armed": False},
            is_udp=True,
            agent={
                "ok": True,
                "owner": "vision",
                "has_vision": True,
                "has_detector": True,
                "vision_mode": "track",
                "track_mode": "cascade",
                "yaw_kp": "not-a-number",
                "yaw_kd": float("nan"),
            },
        )
        self.gs.snapshot = lambda: snap

        # _refresh 不得因非法 yaw_kp/NaN 崩溃，且必须放行 DISARM/STOP/Ping，同时锁定写控件
        self.win._refresh()
        self.assertTrue(self.win.btn_disarm.isEnabled())
        self.assertTrue(self.win.btn_stop.isEnabled())
        self.assertTrue(self.win.btn_ping.isEnabled())
        self.assertFalse(self.win.drive_controls.isEnabled())
        self.assertFalse(self.win.gimbal_controls.isEnabled())
        self.assertFalse(self.win.steer_controls.isEnabled())
        self.assertFalse(self.win.sonar_controls.isEnabled())
        self.assertFalse(self.win.sl_lvl.isEnabled())
        self.assertFalse(self.win.sp_lvl.isEnabled())
        self.assertFalse(self.win.chk_tel.isEnabled())
        self.assertFalse(self.win.btn_pid_heading.isEnabled())
        self.assertFalse(self.win.btn_pid_line.isEnabled())
        self.assertFalse(self.win.btn_pid_speed.isEnabled())
        self.assertFalse(self.win.grp_enc.isEnabled())
        self.assertFalse(self.win.btn_link.isEnabled())
        self.assertTrue(all(not b.isEnabled() for b in self.win._mode_btns.values()))
        self.assertIn("视觉追踪接管", self.win.gimbal_controls.toolTip())

    def test_disconnected_rc_armed_moving_and_reject_banner_gating(self) -> None:
        # 1. 未连接：所有设备写/读/急停按钮统一置灰
        snap_disc = self._make_snap(connected=False)
        self.gs.snapshot = lambda: snap_disc
        self.win._refresh()
        for w in (
            self.win.btn_link, self.win.btn_disarm, self.win.btn_stop, self.win.btn_ping,
            self.win.steer_controls, self.win.gimbal_controls, self.win.sonar_controls,
            self.win.sl_lvl, self.win.sp_lvl, self.win.chk_cl, self.win.chk_tel,
            self.win.btn_yaw, self.win.btn_pid_heading, self.win.btn_pid_line,
            self.win.btn_pid_speed, self.win.grp_enc, self.win.btn_ap_at,
            self.win.btn_steer_ak, self.win.btn_steer_ar,
        ):
            self.assertFalse(w.isEnabled())
        self.assertTrue(all(not b.isEnabled() for b in self.win._mode_btns.values()))

        # 2. RC 已武装（静止）：调参 + 模式 + Offboard+Arm + TRACK + AK/AR 均可用，DISARM/STOP/Ping/遥测开关保留
        snap_rc_arm = self._make_snap(
            {"mode": 0, "mode_name": "RC", "armed": True, "failsafe": False, "pwm_l": 0, "pwm_r": 0},
            is_udp=True,
            agent={"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"},
            last_cmd_reject={"seq": 7, "cmd": "SetReady(1)", "result": "NOT_ARMED", "msg": "SetReady(1) -> NOT_ARMED", "age_s": 0.2},
        )
        self.gs.snapshot = lambda: snap_rc_arm
        self.win._refresh()
        for w in (
            self.win.btn_disarm, self.win.btn_stop, self.win.btn_ping, self.win.chk_tel,
            self.win.btn_link, self.win.steer_controls, self.win.gimbal_controls,
            self.win.sonar_controls, self.win.sl_lvl, self.win.sp_lvl, self.win.chk_cl,
            self.win.btn_yaw, self.win.btn_pid_heading, self.win.btn_pid_line,
            self.win.btn_pid_speed, self.win.grp_enc, self.win.btn_ap_at,
            self.win.btn_at, self.win.btn_steer_ak, self.win.btn_steer_ar,
            self.win._vision_mode_btns["track"],
        ):
            self.assertTrue(w.isEnabled())
        self.assertTrue(all(b.isEnabled() for b in self.win._mode_btns.values()))
        self.assertIn("SetReady(1) -> NOT_ARMED", self.win.banner_perm.text())

        # 2b. RC 已武装行进中：仍禁切 AK/AR，但调参与切模式保持开放
        snap_rc_moving = self._make_snap({"mode": 0, "mode_name": "RC", "armed": True, "pwm_l": 30, "pwm_r": 30})
        self.gs.snapshot = lambda: snap_rc_moving
        self.win._refresh()
        self.assertFalse(self.win.btn_steer_ak.isEnabled())
        self.assertFalse(self.win.btn_steer_ar.isEnabled())
        self.assertIn("静止", self.win.btn_steer_ak.toolTip())
        self.assertTrue(all(b.isEnabled() for b in self.win._mode_btns.values()))

        # 3. Offboard + Armed 行进中禁切 AK/AR，静止恢复可切换
        snap_moving = self._make_snap({"mode": 3, "mode_name": "Offboard", "armed": True, "pwm_l": 30, "pwm_r": 30})
        self.gs.snapshot = lambda: snap_moving
        self.win._refresh()
        self.assertFalse(self.win.btn_steer_ak.isEnabled())
        self.assertFalse(self.win.btn_steer_ar.isEnabled())
        self.assertIn("静止", self.win.btn_steer_ak.toolTip())

        snap_still = self._make_snap({"mode": 3, "mode_name": "Offboard", "armed": True, "pwm_l": 0, "pwm_r": 0})
        self.gs.snapshot = lambda: snap_still
        self.win._refresh()
        self.assertTrue(self.win.btn_steer_ak.isEnabled())
        self.assertTrue(self.win.btn_steer_ar.isEnabled())

    def test_chassis_track_mode_disables_yaw_pd_knobs(self) -> None:
        self.assertTrue(self.win.sp_ykp.isEnabled())
        self.assertTrue(self.win.sp_ykd.isEnabled())
        self.win.cmb_tmode.setCurrentText("chassis")
        self._app.processEvents()
        self.assertFalse(self.win.sp_ykp.isEnabled())
        self.assertFalse(self.win.sp_ykd.isEnabled())
        self.assertIn("TurnGain", self.win.sp_ykp.toolTip())
        self.assertIn("gimbal/cascade", self.win.sp_ykp.toolTip())
        self.win.cmb_tmode.setCurrentText("cascade")
        self._app.processEvents()
        self.assertTrue(self.win.sp_ykp.isEnabled())
        self.assertTrue(self.win.sp_ykd.isEnabled())

    def test_steer_and_tune_mirror_labels(self) -> None:
        self.win._refresh()
        self.assertIn("最近下发命令", self.win.steer_controls.toolTip())
        self.assertIn("24B 遥测无独立 ch0 回读", self.win.steer_controls.toolTip())
        self.assertIn("上位机本机镜像", self.win.lbl_tune_mirror.text())
        self.assertIn("未从车端回读", self.win.lbl_tune_mirror.text())

    def test_clicking_track_button_resets_pending_drive_ui_before_sending_cmd(self) -> None:
        snap = self._make_snap(
            {"mode": 3, "armed": True},
            is_udp=True,
            agent={"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"},
        )
        self.gs.snapshot = lambda: snap
        self.win._refresh()

        queued = []
        self.win._safe = lambda fn, urgent=False: queued.append(fn)
        calls = []
        self.gs.set_agent_vision = lambda **kw: calls.append(kw)

        # 模拟点击 TRACK 前存在待合并的摇杆/轮速/云台写入与按下的方向键
        self.win._pending["drive"] = lambda: None
        self.win._pending["wheel"] = lambda: None
        self.win._pending["gimbal"] = lambda: None
        self.win._keys.add("fwd")
        self.win.chk_hold.setChecked(True)
        self.win.sp_wl.setValue(40)

        self.win._vision_mode_btns["track"].click()

        self.assertNotIn("drive", self.win._pending)
        self.assertNotIn("wheel", self.win._pending)
        self.assertNotIn("gimbal", self.win._pending)
        self.assertEqual(self.win._keys, set())
        self.assertFalse(self.win.chk_hold.isChecked())
        self.assertEqual(self.win.sp_wl.value(), 0)
        self.assertEqual(len(queued), 1)
        queued[0]()
        self.assertEqual(calls, [{"vision_mode": "track"}])

    def test_voice_input_does_not_hijack_wasd_and_key_release_still_zeros(self) -> None:
        sent = []
        self.win._apply_drive = lambda trn, thr, immediate=False: sent.append((trn, thr, immediate))
        self.win.isActiveWindow = lambda: True

        # 1. 焦点在语音输入框时，按 W 不应触发 WASD 驾驶
        self.win.ed_voice.setFocus()
        self._app.processEvents()
        orig_focus = QtWidgets.QApplication.focusWidget
        QtWidgets.QApplication.focusWidget = staticmethod(lambda: self.win.ed_voice)
        try:
            ev_press = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_W"], Qt.NoModifier)
            handled = self.win.eventFilter(self.win.ed_voice, ev_press)
        finally:
            QtWidgets.QApplication.focusWidget = orig_focus
        self.assertFalse(handled)
        self.assertEqual(self.win._keys, set())
        self.assertEqual(sent, [])

        # 2. 已按住 W 时若焦点切入语音输入框，必须清键归零；松开 W 亦被捕获归零
        self.win._keys.add("fwd")
        self.win._on_focus_changed(self.win.pad, self.win.ed_voice)
        self.assertEqual(self.win._keys, set())
        self.assertEqual(sent[-1], (0, 0, True))

        sent.clear()
        self.win._keys.add("fwd")
        QtWidgets.QApplication.focusWidget = staticmethod(lambda: self.win.ed_voice)
        try:
            ev_rel = QtGui.QKeyEvent(EV_KEY_RELEASE, KEY["Key_W"], Qt.NoModifier)
            handled_rel = self.win.eventFilter(self.win.ed_voice, ev_rel)
        finally:
            QtWidgets.QApplication.focusWidget = orig_focus
        self.assertTrue(handled_rel)
        self.assertEqual(self.win._keys, set())
        self.assertEqual(sent[-1], (0, 0, True))

    def test_voice_submit_returns_focus_and_space_stop_cancels_voice_queue(self) -> None:
        # 按钮全部 NoFocus，避免抢走 Space 急停焦点（含新增「按住说话」PTT 按钮）
        for w in (
            self.win.btn_voice_toggle,
            self.win.btn_voice_send,
            self.win.btn_voice_ptt,
            self.win.btn_voice_cancel,
            self.win.chk_voice_auto_arm,
            self.win.chk_voice_tts,
        ):
            self.assertEqual(w.focusPolicy(), Qt.NoFocus)
        self.assertFalse(self.win.chk_voice_tts.isChecked())

        submitted = []
        cancelled = []
        self.win._voice.submit_text = lambda text: submitted.append(text)
        self.win._voice.cancel_all = lambda **kw: cancelled.append(kw)

        self.win.ed_voice.setFocus()
        self.win.ed_voice.setText("声呐看左边")
        self.win._on_voice_submit()
        self.assertEqual(submitted, ["声呐看左边"])
        self.assertEqual(self.win.ed_voice.text(), "")
        self.assertFalse(self.win.ed_voice.hasFocus())

        # Space 急停同步取消语音队列并触发 emergency_stop
        urgent_calls = []
        self.win._safe = lambda fn, urgent=False: urgent_calls.append((fn, urgent))
        self.win._on_stop()
        self.assertEqual(len(cancelled), 1)
        self.assertEqual(len(urgent_calls), 1)
        self.assertTrue(urgent_calls[0][1])

    def test_voice_status_renders_from_threadsafe_snapshot_and_demo_starts_cleanly(self) -> None:
        self.win._voice._set_status("done", "声呐→180°", text="声呐看左边", source="llm", latency_ms=1320.0)
        self.win._refresh()
        self.assertIn("声呐→180°", self.win.lbl_voice_status.text())
        self.assertIn("1320ms", self.win.lbl_voice_status.text())
        self.assertFalse(self.win.btn_voice_cancel.isEnabled())

        # 验证 DemoCarClient 离线挂载到 Qt 窗口零音频依赖正常启动与刷新
        from voice.demo_client import DemoCarClient

        demo_gs = GroundStation()
        demo_gs.client = DemoCarClient(car="akeman", with_vision=True)
        demo_gs.connect_serial("demo://akeman", 115200)
        demo_win = dashboard_qt.QtGroundStationWindow(demo_gs, initial_port="demo://akeman", persist_settings=False)
        try:
            demo_win._timer.stop()
            demo_win._flush_timer.stop()
            demo_win._refresh()
            self.assertFalse(demo_win.voice_bar.isHidden())
            self.assertFalse(demo_win.chk_voice_auto_arm.isChecked())
            demo_win.btn_voice_toggle.click()
            self.assertTrue(demo_win.voice_bar.isHidden())
            demo_win.btn_voice_toggle.click()
            self.assertFalse(demo_win.voice_bar.isHidden())
        finally:
            demo_win.close()
            self._app.processEvents()

    def test_voice_ptt_nofocus_space_stop_and_close_abort_recording_plus_dry_run_limits(self) -> None:
        class _FakeRec:
            def __init__(self) -> None:
                self.sample_rate = 16000
                self.max_duration_s = 10.0
                self.started = 0
                self.stopped = 0
                self.aborted = 0

            def start(self) -> str:
                self.started += 1
                return "arecord"

            def stop(self) -> bytes:
                self.stopped += 1
                return b"\x01\x00" * 1600

            def abort(self) -> None:
                self.aborted += 1

        rec = _FakeRec()
        self.win._voice._recorder = rec
        self.assertEqual(self.win.btn_voice_ptt.focusPolicy(), Qt.NoFocus)

        # 1. 按下 PTT 开始录音，由主线程 _refresh() 从快照渲染按钮状态
        self.win.btn_voice_ptt.pressed.emit()
        self.win._refresh()
        self.assertEqual(rec.started, 1)
        self.assertTrue(self.win._voice.status_snapshot()["recording"])
        self.assertEqual(self.win.btn_voice_ptt.text(), "松开识别…")
        self.assertTrue(self.win.btn_voice_cancel.isEnabled())

        # 2. 录音途中按 Space 急停（_on_stop）：立即中止录音，随后松开 PTT 不得触发转写
        urgent_calls = []
        self.win._safe = lambda fn, urgent=False: urgent_calls.append((fn, urgent))
        self.win._on_stop()
        self.win._refresh()
        self.assertGreaterEqual(rec.aborted, 1)
        self.assertFalse(self.win._voice.status_snapshot()["recording"])
        self.assertEqual(self.win.btn_voice_ptt.text(), "按住说话 (V)")
        self.assertEqual(len(urgent_calls), 1)
        self.assertTrue(urgent_calls[0][1])

        self.win.btn_voice_ptt.released.emit()
        self.assertEqual(rec.stopped, 0)

        # 3. 再次按下 PTT 后直接关闭窗口：closeEvent 必须中止在途录音
        rec_close = _FakeRec()
        dry_win = dashboard_qt.QtGroundStationWindow(
            self.gs,
            persist_settings=False,
            max_throttle=30,
            dry_run=True,
        )
        try:
            dry_win._timer.stop()
            dry_win._flush_timer.stop()
            dry_win._cmd_stop.set()
            dry_win._cmd_worker.join(timeout=0.5)
            dry_win._voice._recorder = rec_close
            self.assertTrue(dry_win._voice.dry_run)
            self.assertIn("DRY-RUN", dry_win.windowTitle())
            self.assertEqual(
                (
                    dry_win._voice.validator.limits.max_forward_throttle,
                    dry_win._voice.validator.limits.max_reverse_throttle,
                ),
                (30, 20),
            )
            dry_win.btn_voice_ptt.pressed.emit()
            self.assertTrue(dry_win._voice.status_snapshot()["recording"])
            dry_win.close()
            self._app.processEvents()
            self.assertGreaterEqual(rec_close.aborted, 1)
            self.assertFalse(dry_win._voice.status_snapshot()["recording"])
        finally:
            dry_win.close()
            self._app.processEvents()

    def test_voice_three_stage_trace_bar_and_tts_checkbox(self) -> None:
        # 初始无活动时 3 段追踪条隐藏
        self.assertTrue(self.win.voice_trace_bar.isHidden())
        self.assertFalse(self.win.chk_voice_tts.isChecked())

        # 1. 纠偏高亮（原词 -> 归一化词）+ [RULE 0ms] + 计划 + 完成 ✔
        self.win._voice._set_status(
            "done",
            "声呐→180°",
            text="声纳看左",
            norm_text="声呐看左",
            input_via="mic",
            plan_summary="声呐→180°",
            source="fastpath",
            latency_ms=0.0,
        )
        self.win._refresh()
        self.assertFalse(self.win.voice_trace_bar.isHidden())
        self.assertIn("🎤", self.win.lbl_voice_stage_in.text())
        self.assertIn("声纳看左", self.win.lbl_voice_stage_in.text())
        self.assertIn("→", self.win.lbl_voice_stage_in.text())
        self.assertIn("声呐看左", self.win.lbl_voice_stage_in.text())
        self.assertIn("[RULE 0ms]", self.win.lbl_voice_stage_route.text())
        self.assertIn("声呐→180°", self.win.lbl_voice_stage_route.text())
        self.assertIn("✔", self.win.lbl_voice_stage_exec.text())

        # 2. LLM 执行中进度与 [LLM 920ms]
        self.win._voice._set_status(
            "running",
            "执行中 [1/2] 前进2s",
            text="往前走两秒再左转",
            norm_text="往前走两秒再左转",
            input_via="text",
            plan_summary="前进2s → 原地左转90°",
            source="llm",
            latency_ms=920.0,
            step_progress="1/2 前进2s",
        )
        self.win._refresh()
        self.assertIn("⌨", self.win.lbl_voice_stage_in.text())
        self.assertNotIn("→", self.win.lbl_voice_stage_in.text())
        self.assertIn("[LLM 920ms]", self.win.lbl_voice_stage_route.text())
        self.assertIn("1/2 前进2s", self.win.lbl_voice_stage_exec.text())

        # 3. 门控拒答显示 [GATE 0ms] 与 ⚠
        self.win._voice._set_status(
            "rejected",
            "录音过短，请按住说完再松开",
            text="",
            norm_text="",
            input_via="mic",
            plan_summary="",
            source="gate",
            latency_ms=0.0,
        )
        self.win._refresh()
        self.assertIn("[GATE 0ms]", self.win.lbl_voice_stage_route.text())
        self.assertIn("⚠", self.win.lbl_voice_stage_exec.text())

        # 4. 折叠指令条时同步隐藏 3 段追踪条；勾选语音播报同步到 VoiceController
        self.win.btn_voice_toggle.click()
        self.assertTrue(self.win.voice_trace_bar.isHidden())
        self.win.btn_voice_toggle.click()
        self.assertFalse(self.win.voice_trace_bar.isHidden())
        self.win.chk_voice_tts.setChecked(True)
        self.assertTrue(self.win._voice.status_snapshot()["tts_enabled"])

    def test_v_key_ptt_five_focus_guards_and_decision_2b_non_interrupt(self) -> None:
        self.win.isActiveWindow = lambda: True
        started = []
        stopped = []
        aborted = []
        cancelled = []
        self.win._voice.start_ptt = lambda: (started.append(1), True)[1]
        self.win._voice.stop_ptt_and_submit = lambda: (stopped.append(1), True)[1]
        self.win._voice.abort_ptt = lambda: (aborted.append(1), True)[1]
        self.win._voice.cancel_all = lambda **kw: cancelled.append(kw)
        drive_sent = []
        self.win._apply_drive = lambda trn, thr, immediate=False: drive_sent.append((trn, thr, immediate))

        orig_focus = QtWidgets.QApplication.focusWidget
        try:
            # 1. 输入框焦点退让：焦点在 ed_voice 时按 V 不拦截
            QtWidgets.QApplication.focusWidget = staticmethod(lambda: self.win.ed_voice)
            ev_in = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier)
            self.assertFalse(self.win.eventFilter(self.win.ed_voice, ev_in))
            self.assertEqual(started, [])

            # 2. 修饰键放行：Ctrl+V 不触发 PTT
            QtWidgets.QApplication.focusWidget = staticmethod(lambda: self.win.pad)
            ctrl_mod = getattr(Qt, "ControlModifier", None)
            if ctrl_mod is None:
                ctrl_mod = Qt.KeyboardModifier.ControlModifier
            ev_ctrl_v = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], ctrl_mod)
            self.assertFalse(self.win.eventFilter(self.win.pad, ev_ctrl_v))
            self.assertEqual(started, [])

            # 3. 决策 2-B：普通按 V 仅释放并发按住的 WASD 键盘键，严禁调用 cancel_all()
            self.win._keys.add("fwd")
            ev_v_down = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier)
            self.assertTrue(self.win.eventFilter(self.win.pad, ev_v_down))
            self.assertEqual(len(started), 1)
            self.assertTrue(self.win._ptt_key_down)
            self.assertEqual(self.win._keys, set())
            self.assertEqual(drive_sent[-1], (0, 0, True))
            self.assertEqual(cancelled, [])  # 绝不中断在途语音动作队列

            # 4. 忽略 isAutoRepeat()（长按连发不重复触发 start_ptt / stop_ptt）
            ev_v_rep = QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier, "", True)
            self.assertTrue(self.win.eventFilter(self.win.pad, ev_v_rep))
            self.assertEqual(len(started), 1)

            # 正常松开 V 提交转写
            ev_v_up = QtGui.QKeyEvent(EV_KEY_RELEASE, KEY["Key_V"], NoModifier)
            self.assertTrue(self.win.eventFilter(self.win.pad, ev_v_up))
            self.assertEqual(len(stopped), 1)
            self.assertFalse(self.win._ptt_key_down)

            # 5. 按住 V 期间按 Space：立即急停、cancel_all 并置 _ptt_key_down=False，后续松开 V 不提交
            urgent_calls = []
            self.win._safe = lambda fn, urgent=False: urgent_calls.append((fn, urgent))
            self.win.eventFilter(self.win.pad, QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier))
            self.assertTrue(self.win._ptt_key_down)
            self.win.eventFilter(self.win.pad, QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_Space"], NoModifier))
            self.assertFalse(self.win._ptt_key_down)
            self.assertEqual(len(cancelled), 1)
            self.assertEqual(len(urgent_calls), 1)
            self.assertTrue(urgent_calls[0][1])
            self.win.eventFilter(self.win.pad, QtGui.QKeyEvent(EV_KEY_RELEASE, KEY["Key_V"], NoModifier))
            self.assertEqual(len(stopped), 1)  # 仍为 1，未再次提交

            # 6. 窗口失焦（WindowDeactivate / not isActiveWindow / 焦点切入输入框）立即 abort_ptt() 丢弃录音
            self.win.eventFilter(self.win.pad, QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier))
            self.assertTrue(self.win._ptt_key_down)
            self.win.eventFilter(self.win, QtCore.QEvent(EV_WINDOW_DEACTIVATE))
            self.assertFalse(self.win._ptt_key_down)
            self.assertEqual(len(aborted), 1)
            self.win.eventFilter(self.win.pad, QtGui.QKeyEvent(EV_KEY_RELEASE, KEY["Key_V"], NoModifier))
            self.assertEqual(len(stopped), 1)

            # _on_focus_changed 切入输入框同样立即 abort_ptt()
            self.win.eventFilter(self.win.pad, QtGui.QKeyEvent(EV_KEY_PRESS, KEY["Key_V"], NoModifier))
            self.assertTrue(self.win._ptt_key_down)
            self.win._on_focus_changed(self.win.pad, self.win.ed_voice)
            self.assertFalse(self.win._ptt_key_down)
            self.assertEqual(len(aborted), 2)
        finally:
            QtWidgets.QApplication.focusWidget = orig_focus

    def test_qt_cli_args_and_window_passthrough(self) -> None:
        # 1. dashboard_qt.build_parser() & main.build_parser() 默认值与显式参数
        q_def = dashboard_qt.build_parser().parse_args([])
        self.assertEqual(q_def.yaw_left_sign, -1)
        self.assertFalse(q_def.no_beep)
        self.assertFalse(q_def.tts)

        q_ov = dashboard_qt.build_parser().parse_args(["--no-beep", "--tts", "--yaw-left-sign", "1"])
        self.assertEqual(q_ov.yaw_left_sign, 1)
        self.assertTrue(q_ov.no_beep)
        self.assertTrue(q_ov.tts)

        m_ov = desktop_main.build_parser().parse_args(["--no-beep", "--tts", "--yaw-left-sign", "1"])
        self.assertEqual((m_ov.yaw_left_sign, m_ov.no_beep, m_ov.tts), (1, True, True))

        # 2. QtGroundStationWindow 正确透传 yaw_left_sign / beep_enabled / tts_enabled
        custom_win = dashboard_qt.QtGroundStationWindow(
            self.gs,
            persist_settings=False,
            yaw_left_sign=1,
            beep_enabled=False,
            tts_enabled=True,
        )
        try:
            custom_win._timer.stop()
            custom_win._flush_timer.stop()
            custom_win._cmd_stop.set()
            custom_win._cmd_worker.join(timeout=0.5)
            self.assertEqual(custom_win._voice.validator.limits.yaw_left_sign, 1)
            self.assertFalse(custom_win._voice.feedback.beep_enabled)
            self.assertTrue(custom_win._voice.feedback.tts_enabled)
            self.assertTrue(custom_win.chk_voice_tts.isChecked())
        finally:
            custom_win.close()
            self._app.processEvents()


if __name__ == "__main__":
    unittest.main()
