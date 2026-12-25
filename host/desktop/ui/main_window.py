"""host/desktop/ui/main_window.py — 精简主窗体（按 (rx_seq, dirty_bits) 增量刷新、零线程风暴、显式注入）。

线程与软依赖约定：
  - 所有 UI 操作严格运行在 Qt 主线程，网络/串口 I/O 与命令派发委托 CarSession 与单命令工作线程；
  - 语音状态栏（VoiceBarPlugin）为可选软依赖插件。

核心设计不变量：
  1. 断开或无新事件帧时零空转重绘（由 CarSession.consume_dirty() 驱动）；
  2. 松键/松摇杆归零走单命令工作线程高优槽位（_urgent_cmd），彻底消除每键新建 OS 线程风暴；
  3. 仅真急停（Space / 急停 STOP）同步中断语音/PTT/Auto-Tune 并直发 System.Stop；
  4. 统一通过 session.is_echo_locked(key) 防止滑块拖动/写入期间遥测回显造成回弹；
  5. 语音状态栏完全由独立可选的 VoiceBarPlugin 承接。
"""
from __future__ import annotations

import collections
import math
import threading
from typing import Any, Callable, Deque, Dict, Optional

import protocol_gen as pgen
import relay
from session import (
    CarSession,
    DIRTY_AGENT,
    DIRTY_ALL,
    DIRTY_CTRL,
    DIRTY_LOG,
    DIRTY_MEDIA,
    DIRTY_TEL,
    DIRTY_TUNE,
)
from ui.gating import (
    CAP_BADGES,
    build_port_options,
    caps_ui_state,
    line_error,
    permission_state,
    ui_control_matrix,
    vision_ui_state,
)
from ui.qt_compat import (
    DRIVE_KEYS,
    EV_KEY_PRESS,
    EV_KEY_RELEASE,
    EV_WINDOW_DEACTIVATE,
    Horizontal,
    KEY,
    NoFocus,
    QtCore,
    QtWidgets,
)
from ui.tabs import (
    CockpitActions,
    DriveTabWidget,
    LeftStageWidget,
    LogTabWidget,
    ScopeTabWidget,
    TuneTabWidget,
    make_btn,
)
from ui.theme import (
    BANNER_STYLES,
    CAP_BADGE_OFF,
    CAP_BADGE_ON,
    CARD_VAL_STYLE,
    DARK_QSS,
    MODE_COLORS,
    PILL_BAD,
    PILL_INFO,
    PILL_OFF,
    PILL_OK,
    PILL_WARN,
    SEND_COALESCE_MS,
    VISION_MODE_COLORS,
    pill_style,
)
from ui.voice_bar import VoiceBarPlugin


class CockpitWindow(QtWidgets.QMainWindow):
    """TinyGo STM32 统一 Qt 驾驶舱主窗体。"""

    def __init__(
        self,
        session: CarSession,
        *,
        voice_controller: Optional[Any] = None,
        initial_port: str = "",
        initial_baud: int = 115200,
    ) -> None:
        super().__init__()
        self.session = session
        self.setWindowTitle("TinyGo STM32 智能小车驾驶舱 (Protocol v2)")
        self.resize(1340, 820)
        self.setStyleSheet(DARK_QSS)

        self._initial_port = initial_port
        self._initial_baud = initial_baud
        self._last_saved_port = initial_port
        self._keys: set[str] = set()
        self._vision_owned = False
        self._last_rx_seq = -1
        self._last_ctrl_key: Any = None
        self._last_media_seq = -1
        self._last_log_seq = 0
        self._last_log_filter = "ALL"
        self._agent_synced_once = False
        self._last_tune_result_id = 0
        self._left_collapsed = False
        self._left_view_mode = "chassis"
        self._auto_switched_fpv = False
        self._repaint_count = 0  # 供离屏单测验证断开/静默态零空转

        # 单命令工作线程 + 高优槽位（松键归零绝不新建 OS 线程）
        self._cmd_lock = threading.Lock()
        self._cmd_cond = threading.Condition(self._cmd_lock)
        self._urgent_cmd: Optional[Callable[[], None]] = None
        self._cmd_queue: Deque[Callable[[], None]] = collections.deque(maxlen=64)
        self._cmd_closed = False
        self._cmd_thread = threading.Thread(target=self._cmd_worker_loop, daemon=True, name="ui-cmd-worker")
        self._cmd_thread.start()

        # 滑块/摇杆合并节流表
        self._pending: Dict[str, Callable[[], None]] = {}
        self._coalesce_timer = QtCore.QTimer(self)
        self._coalesce_timer.setInterval(SEND_COALESCE_MS)
        self._coalesce_timer.timeout.connect(self._flush_pending)
        self._coalesce_timer.start()

        # 构建 UI
        self._voice_bar: Optional[VoiceBarPlugin] = None
        self._build_ui(voice_controller)

        # 事件过滤器（Space 急停 / WASD / V 键 PTT 5 重防呆）
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.installEventFilter(self)
            app.focusChanged.connect(self._on_focus_changed)

        # 60ms 轮询门控：仅在 (rx_seq, dirty_bits) 变化时刷新对应分区，断开态零重绘
        self._refresh_timer = QtCore.QTimer(self)
        self._refresh_timer.setInterval(60)
        self._refresh_timer.timeout.connect(self.refresh_once)
        self._refresh_timer.start()
        self.refresh_once(force=True)

    # ------------------------------------------------------------------ 命令工作线程（高优槽位零线程风暴）
    def _cmd_worker_loop(self) -> None:
        while True:
            with self._cmd_cond:
                while not self._cmd_closed and self._urgent_cmd is None and not self._cmd_queue:
                    self._cmd_cond.wait(timeout=0.5)
                if self._cmd_closed:
                    return
                if self._urgent_cmd is not None:
                    fn = self._urgent_cmd
                    self._urgent_cmd = None
                else:
                    fn = self._cmd_queue.popleft()
            try:
                fn()
            except Exception as exc:
                self.session.log("ERR", f"操作失败: {exc}")

    def _submit_cmd(self, fn: Callable[[], None], *, urgent: bool = False) -> None:
        with self._cmd_cond:
            if self._cmd_closed:
                return
            if urgent:
                self._urgent_cmd = fn
            else:
                self._cmd_queue.append(fn)
            self._cmd_cond.notify()

    def _queue_coalesced(self, key: str, fn: Callable[[], None]) -> None:
        self._pending[key] = fn

    def _flush_pending(self) -> None:
        if not self._pending:
            return
        items = list(self._pending.values())
        self._pending.clear()
        for fn in items:
            self._submit_cmd(fn, urgent=False)

    # ------------------------------------------------------------------ UI 构建
    def _build_ui(self, voice_controller: Optional[Any]) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(10, 8, 10, 8)
        root.setSpacing(6)

        # ---- 顶栏：端口连接 + 核心安全按钮（STOP / Offboard+Arm / Disarm）
        top = QtWidgets.QHBoxLayout()
        top.setSpacing(6)
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setEditable(True)
        self.cmb_port.setMinimumWidth(210)
        self.cmb_port.currentTextChanged.connect(self._update_baud_enabled)
        self.cmb_baud = QtWidgets.QComboBox()
        self.cmb_baud.addItems(["115200", "57600", "38400", "9600"])
        self.cmb_baud.setCurrentText(str(self._initial_baud))
        self.cmb_baud.setFixedWidth(84)
        self.btn_refresh = make_btn("刷新", self._refresh_ports, no_focus=True)
        self.btn_conn = make_btn("连接", self._on_toggle_connect, "btnPrimary", no_focus=True)

        self.pill_conn = QtWidgets.QLabel("未连接")
        self.pill_conn.setStyleSheet(PILL_OFF)
        self.pill_mode = QtWidgets.QLabel("MODE --")
        self.pill_mode.setStyleSheet(PILL_OFF)
        self.pill_arm = QtWidgets.QLabel("DISARMED")
        self.pill_arm.setStyleSheet(PILL_OFF)
        self.pill_steer = QtWidgets.QLabel("转向 --")
        self.pill_steer.setStyleSheet(PILL_OFF)

        self.btn_arm = make_btn("Offboard + Arm", self._on_enter_offboard, "btnTeal", no_focus=True)
        self.btn_disarm = make_btn("撤防", self._on_disarm, no_focus=True)
        self.btn_stop = make_btn("急停 STOP (Space)", self._on_stop, "btnStop", no_focus=True)

        for w in (
            self.cmb_port, self.cmb_baud, self.btn_refresh, self.btn_conn,
            self.pill_conn, self.pill_mode, self.pill_arm, self.pill_steer,
        ):
            top.addWidget(w)
        top.addStretch(1)
        for w in (self.btn_arm, self.btn_disarm, self.btn_stop):
            top.addWidget(w)
        root.addLayout(top)

        # ---- 权限横幅
        self.lbl_banner = QtWidgets.QLabel()
        self.lbl_banner.setObjectName("banner")
        self.lbl_banner.setWordWrap(True)
        root.addWidget(self.lbl_banner)

        # ---- 可选语音插件条（完全解耦）
        if voice_controller is not None:
            self._voice_bar = VoiceBarPlugin(voice_controller, on_before_ptt=self._clear_keys)
            root.addWidget(self._voice_bar)

        # ---- 显式注入回调
        actions = CockpitActions(
            run_safe=lambda fn: self._submit_cmd(fn, urgent=False),
            queue_coalesced=self._queue_coalesced,
            set_left_view=self._set_left_view,
            set_left_collapsed=self._set_left_collapsed,
            on_vision_mode=self._on_vision_mode,
            on_takeover_pc=lambda: self._submit_cmd(lambda: self.session.set_agent_owner(relay.OWNER_PC), urgent=True),
            on_reset_tracker=lambda: self._submit_cmd(self.session.reset_agent_tracker),
            on_enter_offboard=self._on_enter_offboard,
            on_set_mode=lambda m: self._submit_cmd(lambda m=m: self.session.set_mode(m)),
            on_set_steer_strategy=lambda ak: self._submit_cmd(lambda ak=ak: self.session.set_steer_strategy(ak)),
            on_drive_page=self._set_drive_page,
            on_pad_change=self._on_pad_change,
            on_hold_toggled=self._on_hold_toggled,
            on_kb_toggled=lambda _on: self._clear_keys(),
            on_wheel_change=self._on_wheel_change,
            on_zero_wheels=self._zero_wheels,
            on_level_change=lambda v: self._queue_coalesced("level", lambda v=v: self.session.set_level(v)),
            on_gimbal_change=lambda p, y: self._queue_coalesced("gimbal", lambda p=p, y=y: self.session.set_gimbal_angle(p, y)),
            on_gimbal_center=self._on_gimbal_center,
            on_steer_angle=lambda v: self._queue_coalesced("steer", lambda v=v: self.session.set_steering_angle(v)),
            on_steer_pulse=lambda us: self._submit_cmd(lambda us=us: self.session.set_steering_pulse(us)),
            on_center_steering=self._on_center_steering,
            on_sonar_angle=lambda v: self._queue_coalesced("sonar", lambda v=v: self.session.set_sonar_angle(v)),
            on_closed_loop=lambda on: self._submit_cmd(lambda on=on: self.session.set_closed_loop(on)),
            on_telemetry_toggle=lambda on: self._submit_cmd(lambda on=on: self.session.set_telemetry(on)),
            on_reset_yaw=lambda: self._submit_cmd(self.session.reset_yaw),
            on_ping_sync=lambda: self._submit_cmd(lambda: (self.session.ping(), self.session.request_status())),
            on_export_csv=self._on_export_csv,
            on_line_pid=lambda kp, ki, kd: self._submit_cmd(lambda: self.session.set_line_pid(kp, ki, kd)),
            on_heading_pi=lambda kp, ki, db: self._submit_cmd(lambda: self.session.set_heading_pi(kp, ki, db)),
            on_speed_pid=lambda kp, ki, kd: self._submit_cmd(lambda: self.session.set_speed_pid(kp, ki, kd)),
            on_max_pulses=lambda l, r: self._submit_cmd(lambda: self.session.set_max_pulses(l, r)),
            on_start_autotune=lambda: self.session.start_autotune(),
            on_apply_autotune=self._on_apply_autotune,
            on_export_go=self._on_export_go,
            on_apply_vision_pd=lambda tm, ykp, ykd, pkp, pkd: self._submit_cmd(
                lambda: self.session.set_agent_vision(track_mode=tm, yaw_kp=ykp, yaw_kd=ykd, pitch_kp=pkp, pitch_kd=pkd)
            ),
            on_clear_logs=self.session.clear_logs,
        )

        # ---- 主体分栏
        self.main_split = QtWidgets.QSplitter(Horizontal)
        root.addWidget(self.main_split, 1)

        self.left_stage = LeftStageWidget(actions)
        self.main_split.addWidget(self.left_stage)

        default_pitch, _ = self.session.default_gimbal_center()
        self.drive_tab = DriveTabWidget(actions, default_pitch=default_pitch)
        self.scope_tab = ScopeTabWidget(actions)
        self.tune_tab = TuneTabWidget(actions)
        self.log_tab = LogTabWidget(actions)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self.drive_tab, "驾驶与云台")
        self.tabs.addTab(self.scope_tab, "实时示波器")
        self.tabs.addTab(self.tune_tab, "调参与标定")
        self.tabs.addTab(self.log_tab, "协议日志")
        self.tabs.currentChanged.connect(lambda _idx: self.refresh_once(force=True))

        self.btn_expand_left = make_btn("▶ 展开视口", lambda: self._set_left_collapsed(False), no_focus=True)
        self.btn_expand_left.setVisible(False)
        self.tabs.setCornerWidget(self.btn_expand_left)

        self.main_split.addWidget(self.tabs)
        self.main_split.setStretchFactor(0, 54)
        self.main_split.setStretchFactor(1, 46)
        self.main_split.setSizes([720, 616])

        self._refresh_ports(prefer=self._initial_port)

    # ------------------------------------------------------------------ 视图与连接回调
    def _update_baud_enabled(self, text: str) -> None:
        s = str(text or "").strip().lower()
        is_serial = not (s.startswith("udp://") or s.startswith("demo://"))
        self.cmb_baud.setEnabled(is_serial)

    def _refresh_ports(self, prefer: str = "") -> None:
        options, selected = build_port_options(self.session.list_ports(), prefer=prefer, last_port=self._last_saved_port)
        self.cmb_port.blockSignals(True)
        self.cmb_port.clear()
        for p in options:
            self.cmb_port.addItem(p)
        if selected:
            self.cmb_port.setCurrentText(selected)
        self.cmb_port.blockSignals(False)
        self._update_baud_enabled(self.cmb_port.currentText())

    def _set_left_view(self, mode: str) -> None:
        self._left_view_mode = mode
        for k, b in self.left_stage.view_btns.items():
            b.setChecked(k == mode)
        self.left_stage.vision_canvas.setVisible(mode in ("fpv", "split"))
        self.left_stage.chassis_canvas.setVisible(mode in ("chassis", "split"))

    def _set_left_collapsed(self, collapsed: bool) -> None:
        self._left_collapsed = collapsed
        self.left_stage.setVisible(not collapsed)
        self.btn_expand_left.setVisible(collapsed)

    def _on_toggle_connect(self) -> None:
        if self.session.connected:
            self._clear_keys()
            self._submit_cmd(self.session.disconnect, urgent=True)
            return
        ep = self.cmb_port.currentText().strip()
        if not ep:
            return
        self._last_saved_port = ep
        baud = int(self.cmb_baud.currentText() or 115200)
        self._agent_synced_once = False
        self._auto_switched_fpv = False
        self._submit_cmd(lambda: self.session.connect(ep, baud), urgent=False)

    def _on_enter_offboard(self) -> None:
        self._submit_cmd(self.session.enter_link_and_arm, urgent=False)

    def _on_disarm(self) -> None:
        self._clear_keys()
        self.drive_tab.pad.recenter(notify=False)
        self._submit_cmd(lambda: self.session.set_ready(False), urgent=True)

    def _on_stop(self) -> None:
        """最高优先级急停：中止语音/PTT/Auto-Tune 并直发 System.Stop。"""
        self._pending.clear()
        self._keys.clear()
        self.drive_tab.pad.recenter(notify=False)
        if self._voice_bar is not None:
            self._voice_bar.cancel_all(zero_drive=False, reason="急停已触发")
        self.session.emergency_stop()
        self.refresh_once(force=True)

    def _on_vision_mode(self, mode: str) -> None:
        self._submit_cmd(lambda: self.session.set_agent_vision(vision_mode=mode))

    # ------------------------------------------------------------------ 驾驶与舵机回调（高优槽位零线程风暴）
    def _apply_drive(self, turn: int, throttle: int, *, urgent: bool = False) -> None:
        scale = self.drive_tab.sp_scale.value() / 100.0
        thr = int(round(throttle * scale)) if not self._keys else int(throttle)
        trn = int(round(turn * scale)) if not self._keys else int(turn)
        self.drive_tab.lbl_out.setText(f"下发：T:{thr:+d} / S:{trn:+d}")
        stop_gen = self.session.snapshot()["stop_gen"]
        if urgent:
            self._pending.pop("drive", None)
            self._submit_cmd(lambda: self.session.set_drive_target(thr, trn, stop_gen=stop_gen), urgent=True)
        else:
            self._queue_coalesced("drive", lambda: self.session.set_drive_target(thr, trn, stop_gen=stop_gen))

    def _on_pad_change(self, turn: int, throttle: int, released: bool) -> None:
        self._apply_drive(turn, throttle, urgent=released)

    def _on_hold_toggled(self, on: bool) -> None:
        self.drive_tab.pad.hold = bool(on)
        if not on:
            self.drive_tab.pad.recenter(notify=True)

    def _set_drive_page(self, idx: int) -> None:
        self._clear_keys()
        self.drive_tab.stack_drive.setCurrentIndex(idx)

    def _on_wheel_change(self, wl: int, wr: int) -> None:
        stop_gen = self.session.snapshot()["stop_gen"]
        self._queue_coalesced("wheel", lambda: self.session.set_wheel_target(wl, wr, stop_gen=stop_gen))

    def _zero_wheels(self) -> None:
        for w in (self.drive_tab.sp_wl, self.drive_tab.sl_wl, self.drive_tab.sp_wr, self.drive_tab.sl_wr):
            self._set_silent(w, 0)
        self._pending.pop("wheel", None)
        stop_gen = self.session.snapshot()["stop_gen"]
        self._submit_cmd(lambda: self.session.set_wheel_target(0, 0, stop_gen=stop_gen), urgent=True)

    def _apply_keyboard(self) -> None:
        mag = self.drive_tab.sp_kb.value()
        thr = (mag if "fwd" in self._keys else 0) - (mag if "back" in self._keys else 0)
        trn = (mag if "right" in self._keys else 0) - (mag if "left" in self._keys else 0)
        self.drive_tab.pad.set_external(trn, thr)
        self._apply_drive(trn, thr, urgent=(trn == 0 and thr == 0))

    def _clear_keys(self) -> None:
        if self._keys:
            self._keys.clear()
            self.drive_tab.pad.set_external(0, 0)
            if self.drive_tab.stack_drive.currentIndex() == 0:
                self._apply_drive(0, 0, urgent=True)

    def _on_gimbal_center(self) -> None:
        self._pending.pop("gimbal", None)
        p, y = self.session.default_gimbal_center()
        self._set_silent(self.drive_tab.sp_gm_p, p)
        self._set_silent(self.drive_tab.sl_gm_p, p)
        self._set_silent(self.drive_tab.sp_gm_y, y)
        self._set_silent(self.drive_tab.sl_gm_y, y)
        self._submit_cmd(lambda: self.session.set_gimbal_angle(p, y), urgent=False)

    def _on_center_steering(self) -> None:
        self._pending.pop("steer", None)
        self._set_silent(self.drive_tab.sp_str, 90)
        self._set_silent(self.drive_tab.sl_str, 90)
        self._submit_cmd(self.session.center_steering, urgent=False)

    def _on_apply_autotune(self) -> None:
        self._submit_cmd(self.session.apply_autotune_to_firmware)

    def _on_export_go(self) -> None:
        snippet = self.session.build_go_config_snippet()
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("导出 firmware config.go 片段")
        dlg.resize(560, 420)
        lay = QtWidgets.QVBoxLayout(dlg)
        ed = QtWidgets.QPlainTextEdit()
        ed.setPlainText(snippet)
        ed.setReadOnly(True)
        ed.setStyleSheet("font-family: monospace; font-size: 12px;")
        lay.addWidget(ed)
        btn_close = make_btn("关闭", dlg.accept)
        lay.addWidget(btn_close)
        dlg.exec_() if hasattr(dlg, "exec_") else dlg.exec()

    def _on_export_csv(self) -> None:
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "导出遥测 CSV", "telemetry.csv", "CSV (*.csv)")
        if path:
            rows = self.session.export_csv(path)
            self.session.log("SYS", f"已导出 {rows} 条遥测记录至 {path}")

    # ------------------------------------------------------------------ 键盘与焦点防呆
    def _on_focus_changed(self, _old, new) -> None:
        active = self.isActiveWindow()
        if self._keys and (
            new is None or isinstance(new, (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit)) or not active
        ):
            self._clear_keys()
        if self._voice_bar is not None:
            self._voice_bar.handle_focus_or_deactivate(new, window_active=active)

    def eventFilter(self, obj, ev) -> bool:
        et = ev.type()
        if et == EV_WINDOW_DEACTIVATE:
            self._clear_keys()
            if self._voice_bar is not None:
                self._voice_bar.abort_ptt()
            return False
        if et not in (EV_KEY_PRESS, EV_KEY_RELEASE):
            return False
        if not self.isActiveWindow():
            self._clear_keys()
            if self._voice_bar is not None:
                self._voice_bar.abort_ptt()
            return False

        target = QtWidgets.QApplication.focusWidget() or self
        if obj is not target:
            return False

        key = ev.key()
        action = DRIVE_KEYS.get(key)
        if et == EV_KEY_RELEASE and action is not None and action in self._keys and not ev.isAutoRepeat():
            self._keys.discard(action)
            if self.drive_tab.stack_drive.currentIndex() == 0:
                self._apply_keyboard()
            return True

        in_input = isinstance(target, (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit))
        if key == KEY["Key_Escape"] and in_input:
            if et == EV_KEY_PRESS:
                target.clearFocus()
                self.setFocus()
            return True
        if in_input:
            return False

        if key == KEY["Key_Space"]:
            if et == EV_KEY_PRESS and not ev.isAutoRepeat():
                self._on_stop()
            return True

        if self._voice_bar is not None:
            v_handled = self._voice_bar.handle_v_key(ev, in_input=in_input)
            if v_handled is not None:
                return v_handled

        kb_active = (
            self.drive_tab.chk_kb.isChecked()
            and self.drive_tab.stack_drive.currentIndex() == 0
            and not self._vision_owned
        )
        if action is None or not kb_active:
            return False
        if ev.isAutoRepeat():
            return True
        if et == EV_KEY_PRESS:
            self._keys.add(action)
        else:
            self._keys.discard(action)
        self._apply_keyboard()
        return True

    # ------------------------------------------------------------------ 增量脏刷新（断开/静默态零重绘）
    @staticmethod
    def _set_silent(widget, val, *, checked: bool = False) -> None:
        if checked:
            if widget.isChecked() == bool(val):
                return
            widget.blockSignals(True)
            widget.setChecked(bool(val))
            widget.blockSignals(False)
        else:
            if widget.value() == val:
                return
            widget.blockSignals(True)
            widget.setValue(val)
            widget.blockSignals(False)

    @staticmethod
    def _set_label(lbl: QtWidgets.QLabel, text: str, style: Optional[str] = None) -> None:
        if lbl.text() != text:
            lbl.setText(text)
        if style is not None and lbl.styleSheet() != style:
            lbl.setStyleSheet(style)

    @staticmethod
    def _apply_ctrl(widget: QtWidgets.QWidget, ctrl: tuple[bool, str]) -> None:
        en, tip = ctrl
        if widget.isEnabled() != en:
            widget.setEnabled(en)
        if tip and widget.toolTip() != tip:
            widget.setToolTip(tip)

    def refresh_once(self, *, force: bool = False) -> None:
        """按 (rx_seq, dirty_bits) 增量刷新 UI；无变化时直接返回，零空转重绘。"""
        if self._voice_bar is not None:
            self._voice_bar.refresh(window_active=self.isActiveWindow())

        rx_seq, dirty = self.session.consume_dirty()
        if force:
            dirty = DIRTY_ALL
        elif rx_seq == self._last_rx_seq and dirty == 0:
            return

        self._last_rx_seq = rx_seq
        self._repaint_count += 1
        snap = self.session.snapshot()
        tel = snap["telemetry"]
        connected = bool(snap["connected"])
        vis = vision_ui_state(snap)
        caps = caps_ui_state(snap)
        ctrl = ui_control_matrix(snap, vis=vis, caps=caps)
        self._vision_owned = vis["vision_owned"]

        # 1. 控件权限矩阵（仅在 flat_key 变化时批量更新）
        if force or ctrl["flat_key"] != self._last_ctrl_key:
            self._last_ctrl_key = ctrl["flat_key"]
            self.btn_conn.setText("断开" if connected else "连接")
            self._set_label(self.pill_conn, f"已连 {snap['port']}" if connected else "未连接", PILL_OK if connected else PILL_OFF)

            self._apply_ctrl(self.btn_stop, ctrl["stop"])
            self._apply_ctrl(self.btn_arm, ctrl["offboard_arm"])
            self._apply_ctrl(self.btn_disarm, ctrl["disarm"])
            for mid, btn in self.drive_tab.mode_btns.items():
                self._apply_ctrl(btn, ctrl["mode"][mid])
            self._apply_ctrl(self.drive_tab.drive_controls, ctrl["drive_controls"])
            self._apply_ctrl(self.drive_tab.btn_steer_ak, ctrl["steer_switch"])
            self._apply_ctrl(self.drive_tab.btn_steer_ar, ctrl["steer_switch"])
            self._apply_ctrl(self.drive_tab.steer_controls, ctrl["steer_controls"])
            self._apply_ctrl(self.drive_tab.gimbal_controls, ctrl["gimbal_controls"])
            self._apply_ctrl(self.drive_tab.sonar_controls, ctrl["sonar_controls"])
            self._apply_ctrl(self.drive_tab.chk_cl, ctrl["encoder_controls"])
            self._apply_ctrl(self.drive_tab.chk_tel, ctrl["telemetry_toggle"])
            self._apply_ctrl(self.drive_tab.btn_yaw, ctrl["imu_controls"])
            self._apply_ctrl(self.drive_tab.btn_ping, ctrl["read"])
            self._apply_ctrl(self.tune_tab.btn_pid_heading, ctrl["imu_controls"])
            self._apply_ctrl(self.tune_tab.btn_pid_line, ctrl["line_controls"])
            self._apply_ctrl(self.tune_tab.btn_pid_speed, ctrl["encoder_controls"])
            self._apply_ctrl(self.tune_tab.grp_enc, ctrl["encoder_controls"])
            self._apply_ctrl(self.tune_tab.btn_at, ctrl["autotune"])
            self._apply_ctrl(self.left_stage.vision_mode_btns["stream"], ctrl["vision_stream"])
            self._apply_ctrl(self.left_stage.vision_mode_btns["detect"], ctrl["vision_detect"])
            self._apply_ctrl(self.left_stage.vision_mode_btns["track"], ctrl["vision_track"])
            self._apply_ctrl(self.left_stage.btn_rst_tr, ctrl["vision_detect"])

            self.drive_tab.lock_drive_bar.setVisible(vis["vision_owned"])
            self.left_stage.vision_bar.setVisible(vis["can_stream"])
            if vis["can_stream"] and not self._auto_switched_fpv:
                self._auto_switched_fpv = True
                self._set_left_view("split")

            # 能力徽章
            self.drive_tab.lbl_caps_unknown.setVisible(not caps["known"])
            for key, bit, _label in CAP_BADGES:
                bdg = self.drive_tab.cap_badges[key]
                bdg.setVisible(caps["known"])
                if caps["known"]:
                    bdg.setStyleSheet(CAP_BADGE_ON if (caps["mask"] & bit) else CAP_BADGE_OFF)
            sp_txt, sp_sty, sp_tip = caps["steer_pill"]
            self._set_label(self.pill_steer, sp_txt, sp_sty)
            self.pill_steer.setToolTip(sp_tip)

            # 更新云台默认水平中位按钮文案（AkeMan 75° / Arcade 80°）
            def_p, def_y = self.session.default_gimbal_center()
            self.drive_tab.btn_gm_mid.setText(f"云台水平回中 ({def_p}°/{def_y}°)")

        # 2. 横幅与核心状态胶囊
        lv, banner_txt, drive_ok, _write_ok = permission_state(snap, vis=vis)
        self._set_label(self.lbl_banner, banner_txt, BANNER_STYLES[lv])
        self.drive_tab.pad.set_status(live=drive_ok, disabled_reason=ctrl["drive_disabled_reason"])

        if dirty & (DIRTY_TEL | DIRTY_CTRL):
            mid = int(tel["mode"])
            self._set_label(self.pill_mode, tel["mode_name"] if connected else "MODE --", pill_style(MODE_COLORS.get(mid, "#334155")) if connected else PILL_OFF)
            if not connected:
                self._set_label(self.pill_arm, "DISARMED", PILL_OFF)
            elif tel["failsafe"]:
                self._set_label(self.pill_arm, f"FS:{tel['failsafe_reason_name']}", PILL_BAD)
            elif tel["armed"]:
                self._set_label(self.pill_arm, "ARMED", PILL_OK)
            else:
                self._set_label(self.pill_arm, "DISARMED", PILL_WARN)

            # 3x2 遥测卡
            dist = int(tel["distance_mm"])
            dist_txt = "无回波" if (not connected or dist == pgen.DISTANCE_INVALID) else f"{dist} mm"
            self._set_label(self.left_stage.cards["dist"], dist_txt, CARD_VAL_STYLE + ("color: #ef4444;" if tel["obstacle"] else "color: #34d399;"))
            self._set_label(self.left_stage.cards["yaw"], f"{tel['yaw_deg']:+.1f}°" if connected else "--", CARD_VAL_STYLE + "color: #a78bfa;")
            self._set_label(self.left_stage.cards["spd"], f"{tel['speed_l']}/{tel['speed_r']}" if connected else "--", CARD_VAL_STYLE + "color: #38bdf8;")
            lerr = line_error(int(tel["line_mask"]))
            self._set_label(self.left_stage.cards["line"], f"{tel['line_mask']:05b} ({'--' if lerr is None else f'{lerr:+d}'})" if connected else "--")
            self._set_label(self.left_stage.cards["cmd"], f"{tel['throttle']:+d}/{tel['turn']:+d} · {tel['maneuver_state_name']}" if connected else "--")
            self._set_label(self.left_stage.cards["ir"], f"IR:{tel['ir_mask']:02b} · L{tel['level']}" if connected else "--")

            gp, gy = int(tel["gimbal_pitch_deg"]), int(tel["gimbal_yaw_deg"])
            self.drive_tab.lbl_gm_live.setText(
                f"Y:{gy if gy <= 180 else '--'}° P:{gp if gp <= 180 else '--'}°"
            )

            # 统一滑块写入代际回显锁（仅在非本地编辑窗口时从遥测回填）
            if connected:
                if not self.session.is_echo_locked("level"):
                    self._set_silent(self.drive_tab.sp_lvl, int(tel["level"]))
                    self._set_silent(self.drive_tab.sl_lvl, int(tel["level"]))
                if not self.session.is_echo_locked("closed_loop"):
                    self._set_silent(self.drive_tab.chk_cl, bool(tel["closed_loop"]), checked=True)
                if not self.session.is_echo_locked("steer") and 0 <= int(tel["steer_deg"]) <= 180:
                    self._set_silent(self.drive_tab.sp_str, int(tel["steer_deg"]))
                    self._set_silent(self.drive_tab.sl_str, int(tel["steer_deg"]))
                if not self.session.is_echo_locked("sonar") and 0 <= int(tel["sonar_deg"]) <= 180:
                    self._set_silent(self.drive_tab.sp_son, int(tel["sonar_deg"]))
                    self._set_silent(self.drive_tab.sl_son, int(tel["sonar_deg"]))
                if not self.session.is_echo_locked("gimbal") and 0 <= gp <= 180 and 0 <= gy <= 180:
                    self._set_silent(self.drive_tab.sp_gm_p, gp)
                    self._set_silent(self.drive_tab.sl_gm_p, gp)
                    self._set_silent(self.drive_tab.sp_gm_y, gy)
                    self._set_silent(self.drive_tab.sl_gm_y, gy)

            if self.left_stage.chassis_canvas.isVisible():
                self.left_stage.chassis_canvas.update_snapshot(snap)

            # 示波器仅在可见且未暂停时重绘
            if self.tabs.currentWidget() is self.scope_tab and not self.scope_tab.paused:
                hist = snap["history"][-180:]
                self.scope_tab.sc_spd.set_series([
                    ("L", "#38bdf8", [float(x["speed_l"]) for x in hist]),
                    ("R", "#fbbf24", [float(x["speed_r"]) for x in hist]),
                ])
                self.scope_tab.sc_dst.set_series([
                    ("Dist", "#34d399", [None if x["distance_mm"] == pgen.DISTANCE_INVALID else float(x["distance_mm"]) for x in hist]),
                ])
                self.scope_tab.sc_yaw.set_series([
                    ("Yaw", "#a78bfa", [float(x["yaw_deg"]) for x in hist]),
                ])

        # 3. 视觉与 Agent 状态
        if dirty & (DIRTY_AGENT | DIRTY_MEDIA | DIRTY_CTRL):
            for mk, btn in self.left_stage.vision_mode_btns.items():
                active = vis["vision_mode"] == mk
                btn.setStyleSheet(
                    f"background-color: {VISION_MODE_COLORS[mk]}; border-color: #ffffff; font-weight: 700;"
                    if active
                    else ""
                )
            if vis["is_udp"]:
                ag = snap.get("agent") or {}
                ag_txt = f"树莓派中枢已连 ({snap['port']}) · Owner:{vis['owner']} · Vision:{vis['vision_mode'] or '--'} · Track:{vis['track_mode']}"
                self._set_label(self.tune_tab.lbl_agent, ag_txt, BANNER_STYLES["ok" if vis["vision_owned"] else "info"])
                if ag and vis["has_detector"] and not self._agent_synced_once:
                    self._agent_synced_once = True
                    if vis["track_mode"] in ("gimbal", "cascade", "chassis"):
                        self.tune_tab.cmb_tmode.setCurrentText(vis["track_mode"])
                    for sp, k in (
                        (self.tune_tab.sp_ykp, "yaw_kp"), (self.tune_tab.sp_ykd, "yaw_kd"),
                        (self.tune_tab.sp_pkp, "pitch_kp"), (self.tune_tab.sp_pkd, "pitch_kd"),
                    ):
                        v = ag.get(k)
                        if isinstance(v, (int, float)) and math.isfinite(v):
                            sp.setValue(float(v))
            else:
                self._set_label(self.tune_tab.lbl_agent, "未通过 udp:// 连接树莓派 car-agent", BANNER_STYLES["off"])

            mseq, mmeta, mjpeg = self.session.latest_media()
            if mseq != self._last_media_seq:
                self._last_media_seq = mseq
                if mmeta is None and not mjpeg:
                    self.left_stage.vision_canvas.clear_media()
                elif self.left_stage.vision_canvas.isVisible():
                    self.left_stage.vision_canvas.update_media(mmeta, mjpeg)

        # 4. Auto-Tune 状态
        if dirty & DIRTY_TUNE:
            at = snap["autotune"]
            self.tune_tab.lbl_tune.setText(str(at["status"]))
            res = at.get("result")
            if res is not None and id(res) != self._last_tune_result_id:
                self._last_tune_result_id = id(res)
                curve = res.get("best_curve") or {}
                ys = curve.get("y") or []
                sp_v = curve.get("sp")
                if ys:
                    self.tune_tab.sc_tune.set_series([("实际 50ms 脉冲", "#34d399", [float(v) for v in ys])], ref_y=float(sp_v) if sp_v else None)

        # 5. 日志（仅日志页可见时增量追加）
        if (dirty & DIRTY_LOG) and self.tabs.currentWidget() is self.log_tab:
            flt = self.log_tab.cmb_log.currentText()
            seq = int(snap["log_seq"])
            if seq != self._last_log_seq or flt != self._last_log_filter:
                logs = snap["logs"]
                can_append = (
                    flt == self._last_log_filter
                    and self._last_log_seq > 0
                    and seq > self._last_log_seq
                    and bool(logs)
                    and logs[0]["seq"] <= self._last_log_seq
                )
                if can_append:
                    lines = [
                        f"[{x['ts']:>8.2f}s] {x['tag']:<4} {x['msg']}"
                        for x in logs
                        if x["seq"] > self._last_log_seq and (flt == "ALL" or x["tag"] == flt)
                    ]
                    if lines:
                        self.log_tab.txt_log.appendPlainText("\n".join(lines))
                else:
                    filtered = [x for x in logs if flt == "ALL" or x["tag"] == flt]
                    self.log_tab.txt_log.setPlainText("\n".join(f"[{x['ts']:>8.2f}s] {x['tag']:<4} {x['msg']}" for x in filtered))
                self._last_log_seq = seq
                self._last_log_filter = flt
                if self.log_tab.chk_autoscroll.isChecked():
                    sb = self.log_tab.txt_log.verticalScrollBar()
                    sb.setValue(sb.maximum())

    def closeEvent(self, event) -> None:
        self._refresh_timer.stop()
        self._coalesce_timer.stop()
        if self._voice_bar is not None:
            self._voice_bar.cancel_all(zero_drive=False, reason="窗口关闭")
            fb = getattr(self._voice_bar.controller, "feedback", None)
            if fb is not None and hasattr(fb, "close"):
                fb.close()
        with self._cmd_cond:
            self._cmd_closed = True
            self._cmd_cond.notify_all()
        self._cmd_thread.join(timeout=0.5)
        self.session.close()
        super().closeEvent(event)
