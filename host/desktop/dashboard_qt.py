#!/usr/bin/env python3
"""
host/desktop/dashboard_qt.py — TinyGo STM32 原生 Qt 桌面上位机（PySide6 / PyQt5 双兼容）

设计原则：界面上每一个控件都 1:1 对应固件真实存在的协议命令与权限规则
（firmware/comm + pkg/protocol），不做“OK 但无动作”的假按钮。

界面架构（1360×840 默认驾驶舱，54% : 46% 可调分栏）：
  顶部栏   ：端点（串口 / udp://，UDP 自动置灰波特率）/ Demo + Offboard+Arm / ARM / DISARM / 急停（Space）
  状态胶囊 ：遥测健康度、控制权(PC/VISION)、模式、ARMED、综合安全状态、外设(PS2/IMU/CL) + TX/RX/TEL/ERR
  全局权限 ：单条权限与控制权横幅（OwnerVision 时显示「一键切回 PC 接管」入口）
  左栏     ：可折叠自适应主视口（FPV 图传 / 底盘态势 / 上下分屏）+ 停靠视觉三态条（仅 UDP 有视觉显示）+ 3×2 遥测卡
  右侧 4 Tab：
    1. 驾驶与云台：四模式切换、Drive 虚拟摇杆 + WASD/方向键（全 Tab 生效）/ Wheel 双轮直控、Level、
       PCA9685 ch0~ch3（二维视觉云台 Yaw/Pitch、Akeman 转向舵机与脉宽、声呐扫描与预设）、闭环/遥测、IMU 清零
    2. 实时示波器：轮速 L/R、超声距离（350mm 参考线）、IMU 偏航，可暂停、导出 CSV（支持收起左栏全宽观察）
    3. 调参与标定：子页切换「固件 PID 与 Auto-Tune」/「视觉追踪 PD (UDP)」；导出 config.go 片段
    4. 协议日志  ：基于单调 log_seq 的实时日志（不会在 200 条后冻结）+ 标签过滤

安全要点：
  - 所有滑条/摇杆/云台写入经 60ms 合并节流（同一 key 只发最新值），避免 STM32 8 槽 Mailbox 溢出；
    摇杆松手/回中/急停的归零立即下发，不经节流。
  - 键盘驾驶支持任意右侧 Tab 边看波形/FPV 边开，同时保持 4 重保护（勾选启用、焦点不在输入框、Drive 页、
    非 OwnerVision；Esc 一键退出输入框焦点；松键/失焦自动归零，忽略 autoRepeat）。
  - OwnerVision / TRACK 态自动锁定底盘与二维云台直控并清零本地摇杆 UI，Space 急停随时直发有效。

用法（Ubuntu 推荐直接用系统 python3-pyqt5）：
  /usr/bin/python3 host/desktop/dashboard_qt.py --demo
  /usr/bin/python3 host/desktop/dashboard_qt.py --port /dev/rfcomm0 --baud 115200
"""

from __future__ import annotations

import argparse
import math
import sys
import queue
import threading
from pathlib import Path
from typing import Callable, Dict, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))
from client import parse_endpoint  # noqa: E402
from ground_station import GroundStation  # noqa: E402


from ui.qt_compat import (  # noqa: E402
    DRIVE_KEYS, EV_KEY_PRESS, EV_KEY_RELEASE,
    Horizontal, KEY, NoFocus,
    QT_BINDING, QtCore, QtWidgets,
)
from ui.styles import (  # noqa: E402
    BANNER_STYLES, CAP_BADGES, CAP_BADGE_OFF, CAP_BADGE_ON, CARD_VAL_STYLE, DARK_QSS,
    MODE_COLORS, PILL_BAD, PILL_INFO, PILL_OFF, PILL_OK,
    PILL_WARN, SEND_COALESCE_MS, SONAR_STOP_MM, VISION_MODE_COLORS,
    build_port_options, caps_ui_state, line_error, permission_state, pill_style, vision_ui_state,
)
from ui.tabs import TabsBuilderMixin  # noqa: E402


class QtGroundStationWindow(TabsBuilderMixin, QtWidgets.QMainWindow):
    def __init__(
        self,
        gs: GroundStation,
        initial_port: str = "",
        initial_baud: int = 115200,
        *,
        persist_settings: bool = True,
        settings=None,
    ) -> None:
        super().__init__()
        self.gs = gs
        self._persist_settings = bool(persist_settings)
        self._settings = settings
        if self._settings is None and self._persist_settings:
            try:
                self._settings = QtCore.QSettings("TinyGo", "GroundStation")
            except Exception:  # noqa: BLE001
                self._settings = None
        saved_port = ""
        if self._settings is not None:
            try:
                raw_saved = self._settings.value("last_port", "")
                if isinstance(raw_saved, str):
                    cand = raw_saved.strip()
                    if cand and cand != "DEMO":
                        parse_endpoint(cand)
                        saved_port = cand
            except Exception:  # noqa: BLE001
                saved_port = ""
        self._last_saved_port = saved_port
        self.setWindowTitle(f"TinyGo STM32 上位机 · {QT_BINDING}")
        self.resize(1360, 840)
        self.setMinimumSize(1024, 680)
        self.setStyleSheet(DARK_QSS)

        self._pending: Dict[str, Callable[[], None]] = {}  # 60ms 合并节流表（同 key 仅保留最新下发回调）
        self._cmd_q: "queue.Queue[Callable[[], None]]" = queue.Queue(maxsize=64)  # 异步指令队列（解耦阻塞串口/UDP I/O 与 GUI 线程）
        self._cmd_stop = threading.Event()                 # 异步指令工作线程退出信号
        self._cmd_worker = threading.Thread(target=self._run_cmd_worker, daemon=True, name="qt-cmd-worker")
        self._cmd_worker.start()
        self._keys: set = set()                            # 当前持续按下的方向驾驶键集合（"fwd"/"back"/"left"/"right"）
        self._last_log_seq = -1                            # 已渲染到日志框的最新单调日志序号
        self._last_log_filter = ""                         # 上次生效的日志标签过滤器（切换时触发全量重绘）
        self._last_media_seq = 0                           # 已送入 VisionCanvas 的最新同步媒体帧序号
        self._agent_synced_once = False                    # UDP 连接后是否已完成首次树莓派视觉参数下拉回填
        self._last_vision_ui_key = None                    # 上次刷新三态按钮高亮/置灰状态的缓存键
        self._last_caps_ui_key = None                      # 上次刷新固件能力徽章与防呆置灰矩阵的缓存键
        self._last_mode_id = -1                            # 上次高亮显示的固件模式号（避免重复改按钮样式）
        self._last_level_synced: Optional[int] = None      # 上次从 24B 遥测反向同步到 UI 滑条的速度档值
        self._last_cl_synced: Optional[bool] = None        # 上次从快照同步到 chk_cl 的值（防异步写未落库时闪跳）
        self._last_tel_synced: Optional[bool] = None       # 上次从快照同步到 chk_tel 的值
        self._scope_paused = False                         # 实时示波器暂停刷新开关
        self._left_view = "chassis"                        # 左栏当前视图："fpv" | "chassis" | "split"
        self._last_has_video: Optional[bool] = None        # 边沿触发左栏自动切换的上一状态
        self._vision_owned = False                         # 当前是否处于 OwnerVision/TRACK 锁态

        self._build_ui(initial_port, initial_baud)
        self.pad.setFocus()  # 启动时不要把焦点留在可编辑串口框里，否则键盘驾驶被屏蔽

        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.installEventFilter(self)
            app.focusChanged.connect(self._on_focus_changed)

        self._flush_timer = QtCore.QTimer(self)
        self._flush_timer.timeout.connect(self._flush_pending)
        self._flush_timer.start(SEND_COALESCE_MS)

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(60)

    # ------------------------------------------------------------------ 构建工具
    @staticmethod
    def _make_metric_card(label: str, init_val: str = "--"):
        box = QtWidgets.QFrame()
        box.setObjectName("metricCard")
        v = QtWidgets.QVBoxLayout(box)
        v.setContentsMargins(8, 4, 8, 4)
        v.setSpacing(1)
        k = QtWidgets.QLabel(label)
        k.setStyleSheet("color: #94a3b8; font-size: 11px; background: transparent;")
        val = QtWidgets.QLabel(init_val)
        val.setStyleSheet(CARD_VAL_STYLE + "color: #f8fafc;")
        v.addWidget(k)
        v.addWidget(val)
        return box, val

    @staticmethod
    def _make_slider_pair(lo: int, hi: int, init: int, on_val: Callable[[int], None], spin_width: int = 72):
        sl = QtWidgets.QSlider(Horizontal)
        sl.setRange(lo, hi)
        sl.setValue(init)
        sp = QtWidgets.QSpinBox()
        sp.setRange(lo, hi)
        sp.setValue(init)
        sp.setFixedWidth(spin_width)
        sl.valueChanged.connect(sp.setValue)
        sp.valueChanged.connect(sl.setValue)
        sp.valueChanged.connect(on_val)
        return sl, sp

    @staticmethod
    def _make_spin(lo: int, hi: int, val: int, width: int = 90) -> QtWidgets.QSpinBox:
        sp = QtWidgets.QSpinBox()
        sp.setRange(lo, hi)
        sp.setValue(int(val))
        sp.setMinimumWidth(width)
        return sp

    @staticmethod
    def _banner() -> QtWidgets.QLabel:
        lb = QtWidgets.QLabel("")
        lb.setObjectName("banner")
        lb.setWordWrap(True)
        lb.setStyleSheet(BANNER_STYLES["off"])
        return lb

    @staticmethod
    def _hint(text: str) -> QtWidgets.QLabel:
        lb = QtWidgets.QLabel(text)
        lb.setObjectName("hint")
        lb.setWordWrap(True)
        return lb

    @staticmethod
    def _set_silent(w, val, *, checked: bool = False) -> None:
        cur = w.isChecked() if checked else w.value()
        if cur != val:
            w.blockSignals(True)
            (w.setChecked if checked else w.setValue)(val)
            w.blockSignals(False)

    @staticmethod
    def _make_btn(
        text: str, slot: Callable, obj_name: str = "", tip: str = "", no_focus: bool = False
    ) -> QtWidgets.QPushButton:
        b = QtWidgets.QPushButton(text)
        if obj_name:
            b.setObjectName(obj_name)
        if tip:
            b.setToolTip(tip)
        if no_focus:
            b.setFocusPolicy(NoFocus)
        b.clicked.connect(slot)
        return b

    # ------------------------------------------------------------------ 主布局
    def _build_ui(self, initial_port: str, initial_baud: int) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(10, 8, 10, 8)
        root.setSpacing(6)

        # ---- 顶部：连接 + 安全
        top = QtWidgets.QHBoxLayout()
        top.setSpacing(6)
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setEditable(True)
        self.cmb_port.setMinimumWidth(200)
        self.cmb_port.setToolTip("直连串口（如 /dev/ttyUSB0、/dev/rfcomm0）或树莓派中继（如 udp://192.168.1.50:9000）")
        self.cmb_baud = QtWidgets.QComboBox()
        for b in (9600, 57600, 115200, 230400, 460800, 921600):
            self.cmb_baud.addItem(str(b))
        self.cmb_baud.setEditable(True)
        self.cmb_baud.setCurrentText(str(initial_baud))
        self.cmb_baud.setFixedWidth(92)
        self.cmb_port.currentTextChanged.connect(self._update_baud_enabled)
        self._refresh_ports(initial_port)
        self._update_baud_enabled(self.cmb_port.currentText())

        btn_ref = self._make_btn("刷新", lambda: self._refresh_ports(self.cmb_port.currentText()))
        self.btn_conn = self._make_btn("连接", self._on_connect_serial, "btnPrimary")
        btn_demo = self._make_btn("Demo 仿真", self._on_connect_demo)
        btn_disc = self._make_btn("断开", self._on_disconnect)

        self.btn_link = self._make_btn(
            "Offboard + Arm", lambda: self._safe(self.gs.enter_link_and_arm), "btnPrimary",
            "SetMode(Offboard) → SetReady(1) → 开启 150ms SetDrive 保活",
        )
        self.btn_arm = self._make_btn(
            "ARM", lambda: self._safe(lambda: self.gs.set_ready(True)), "btnArm",
            "System.SetReady(1)：固件仅在 Offboard 模式下接受",
        )
        self.btn_disarm = self._make_btn(
            "DISARM", lambda: self._safe(lambda: self.gs.set_ready(False)),
            tip="System.SetReady(0)：解除武装（解除后允许调参）",
        )
        btn_stop = self._make_btn("急停 STOP (Space)", self._on_stop, "btnStop", no_focus=True)

        top.addWidget(QtWidgets.QLabel("端点"))
        for w in (self.cmb_port, self.cmb_baud, btn_ref, self.btn_conn, btn_demo, btn_disc):
            top.addWidget(w)
        top.addStretch(1)
        for w in (self.btn_link, self.btn_arm, self.btn_disarm, btn_stop):
            top.addWidget(w)
        root.addLayout(top)

        # ---- 精简状态胶囊栏（7 胶囊 + 帧计数，1280×800 留 ~200px 富余）
        pills = QtWidgets.QHBoxLayout()
        pills.setSpacing(6)
        self.pill: Dict[str, QtWidgets.QLabel] = {}
        for key, txt in (
            ("tel", "未连接"),
            ("owner", "控制权 --"),
            ("mode", "模式 --"),
            ("steer", "转向 --"),
            ("arm", "DISARMED"),
            ("safety", "安全 --"),
            ("hw", "PS2✗ IMU✗ CL✗"),
        ):
            lb = QtWidgets.QLabel(txt)
            lb.setStyleSheet(PILL_OFF)
            if key == "tel":
                lb.setMinimumWidth(175)
            pills.addWidget(lb)
            self.pill[key] = lb
        pills.addStretch(1)
        self.lbl_stats = QtWidgets.QLabel("TX:0  RX:0  TEL:0  ERR:0")
        self.lbl_stats.setStyleSheet("color: #94a3b8; font-family: monospace; font-size: 12px;")
        pills.addWidget(self.lbl_stats)
        root.addLayout(pills)

        # ---- 单点权威权限 / 控制权横幅
        perm_row = QtWidgets.QHBoxLayout()
        perm_row.setSpacing(6)
        self.banner_perm = self._banner()
        self.btn_takeover_pc = self._make_btn(
            "一键切回 PC 接管", self._on_takeover_pc, "btnTeal",
            "发送 set_owner(pc)，退出视觉追踪并将底盘与云台控制权交回 PC", no_focus=True,
        )
        self.btn_takeover_pc.setVisible(False)
        perm_row.addWidget(self.banner_perm, 1)
        perm_row.addWidget(self.btn_takeover_pc)
        root.addLayout(perm_row)

        # ---- 主体：左自适应主视口（可折叠 54%）+ 右 4-Tab 驾驶舱（46%）
        self.main_split = QtWidgets.QSplitter(Horizontal)
        root.addWidget(self.main_split, 1)

        self.left_stage = self._build_left_stage()
        self.main_split.addWidget(self.left_stage)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self._build_tab_drive(), "驾驶与云台")
        self.tabs.addTab(self._build_tab_scope(), "实时示波器")
        self.tabs.addTab(self._build_tab_tune(), "调参与标定")
        self.tabs.addTab(self._build_tab_log(), "协议日志")
        self.tabs.currentChanged.connect(lambda _idx: self._refresh())
        self.btn_expand_left = self._make_btn(
            "▶ 展开视口", lambda: self._set_left_collapsed(False),
            tip="重新展开左侧主视口与遥测卡", no_focus=True,
        )
        self.btn_expand_left.setVisible(False)
        self.tabs.setCornerWidget(self.btn_expand_left)
        self.main_split.addWidget(self.tabs)
        self.main_split.setStretchFactor(0, 54)
        self.main_split.setStretchFactor(1, 46)
        self.main_split.setSizes([720, 616])

    def _update_baud_enabled(self, text: str) -> None:
        is_udp = str(text or "").strip().lower().startswith("udp://")
        self.cmb_baud.setEnabled(not is_udp)
        self.cmb_baud.setToolTip("udp:// 端点无需波特率" if is_udp else "串口波特率")

    def _set_left_view(self, view: str, *, trigger_refresh: bool = True) -> None:
        if view not in ("fpv", "chassis", "split"):
            return
        self._left_view = view
        for k, btn in self._left_view_btns.items():
            self._set_silent(btn, k == view, checked=True)
        self.vision_canvas.setVisible(view in ("fpv", "split"))
        self.chassis.setVisible(view in ("chassis", "split"))
        if view == "split":
            self.viewport_split.setSizes([300, 260])
        if trigger_refresh and hasattr(self, "_timer"):
            self._refresh()

    def _set_left_collapsed(self, collapsed: bool) -> None:
        self.left_stage.setVisible(not collapsed)
        self.btn_expand_left.setVisible(collapsed)
        if not collapsed and hasattr(self, "_timer"):
            self._refresh()

    def _set_tune_subpage(self, idx: int) -> None:
        self.stack_tune.setCurrentIndex(idx)
        if hasattr(self, "_timer"):
            self._refresh()

    def _on_takeover_pc(self) -> None:
        self._safe(lambda: self.gs.set_agent_owner("pc"))

    # ------------------------------------------------------------------ Tab 1：驾驶与执行器
    # ------------------------------------------------------------------ 发送调度
    def _queue(self, key: str, fn: Callable[[], None]) -> None:
        """同一 key 在 60ms 内只发最新一次，防止 STM32 8 槽 Mailbox 被滑条拖动淹没。"""
        self._pending[key] = fn

    def _flush_pending(self) -> None:
        if not self._pending:
            return
        pending, self._pending = self._pending, {}
        for fn in pending.values():
            self._safe(fn)

    def _run_cmd_worker(self) -> None:
        """后台异步命令工作线程：所有串口/UDP 写出均脱离 Qt 主线程，防 /dev/rfcomm0 阻塞冻结界面与 Space 急停。"""
        while not self._cmd_stop.is_set():
            try:
                fn = self._cmd_q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                fn()
            except Exception as exc:  # noqa: BLE001 - GUI 层统一兜底
                self.gs.log("ERR", str(exc))

    def _drain_cmd_queue(self) -> None:
        while True:
            try:
                self._cmd_q.get_nowait()
            except queue.Empty:
                break

    def _safe(self, fn: Callable[[], None], *, urgent: bool = False) -> None:
        """异步调度地面站命令：urgent=True（急停）绕过积压队列立即起线程执行。"""
        if urgent:
            # 急停清空待发普通命令，防止排队旧驾驶在急停后补发
            self._drain_cmd_queue()
            def _run_urgent() -> None:
                try:
                    fn()
                except Exception as exc:  # noqa: BLE001
                    self.gs.log("ERR", str(exc))
            threading.Thread(target=_run_urgent, daemon=True, name="qt-urgent-stop").start()
            return
        try:
            self._cmd_q.put_nowait(fn)
        except queue.Full:
            try:
                self._cmd_q.get_nowait()
            except queue.Empty:
                pass
            try:
                self._cmd_q.put_nowait(fn)
            except queue.Full:
                pass

    # ------------------------------------------------------------------ 驾驶
    def _apply_drive(self, turn: int, throttle: int, immediate: bool = False) -> None:
        self.lbl_out.setText(f"下发：T:{throttle:+d} / S:{turn:+d}")
        if immediate:
            self._pending.pop("drive", None)
            self._safe(lambda: self.gs.set_drive_target(throttle, turn))
        else:
            self._queue("drive", lambda: self.gs.set_drive_target(throttle, turn))

    def _on_pad_change(self, turn: int, throttle: int, released: bool) -> None:
        k = self.sp_scale.value() / 100.0
        t, thr = int(round(turn * k)), int(round(throttle * k))
        self._apply_drive(t, thr, immediate=released or (t == 0 and thr == 0))

    def _on_hold_toggled(self, on: bool) -> None:
        self.pad.hold = bool(on)
        if not on:
            self.pad.recenter(notify=True)

    def _set_drive_page(self, idx: int) -> None:
        """切换 Drive / Wheel：两种命令互斥，切换时先把另一种归零。"""
        self.stack_drive.setCurrentIndex(idx)
        self._clear_keys()
        self.pad.recenter(notify=False)
        self._zero_wheels(send=True)
        if idx == 0:
            self._apply_drive(0, 0, immediate=True)

    def _queue_wheel(self) -> None:
        l, r = self.sp_wl.value(), self.sp_wr.value()
        self._queue("wheel", lambda: self.gs.set_wheel_target(l, r))

    def _zero_wheels(self, send: bool = True) -> None:
        for w in (self.sp_wl, self.sp_wr, self.sl_wl, self.sl_wr):
            self._set_silent(w, 0)
        if send:
            self._pending.pop("wheel", None)
            self._safe(lambda: self.gs.set_wheel_target(0, 0))

    def _apply_keyboard(self) -> None:
        mag = self.sp_kb.value()
        thr = (mag if "fwd" in self._keys else 0) - (mag if "back" in self._keys else 0)
        trn = (mag if "right" in self._keys else 0) - (mag if "left" in self._keys else 0)
        self.pad.set_external(trn, thr)
        self._apply_drive(trn, thr, immediate=(trn == 0 and thr == 0))

    def _clear_keys(self) -> None:
        if self._keys:
            self._keys.clear()
            self.pad.set_external(0, 0)
            if self.stack_drive.currentIndex() == 0:
                self._apply_drive(0, 0, immediate=True)

    def _on_focus_changed(self, _old, new) -> None:
        if self._keys and isinstance(new, (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit)):
            self._clear_keys()

    def eventFilter(self, obj, ev) -> bool:  # noqa: N802 - Qt API
        et = ev.type()
        if et not in (EV_KEY_PRESS, EV_KEY_RELEASE):
            return False
        # 每个按键事件只处理一次：只认当前焦点控件（或无焦点时的主窗口）作为接收者
        target = QtWidgets.QApplication.focusWidget() or self
        if obj is not target or not self.isActiveWindow():
            return False
        key = ev.key()
        action = DRIVE_KEYS.get(key)
        # 无论焦点是否已落入输入框，只要松开已按下的驾驶键就必须清键归零，杜绝粘滞失控
        if et == EV_KEY_RELEASE and action is not None and action in self._keys and not ev.isAutoRepeat():
            self._keys.discard(action)
            if self.stack_drive.currentIndex() == 0:
                self._apply_keyboard()
            return True
        in_input = isinstance(target, (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit))
        # Esc 一键退出输入框焦点，便于随时触发 Space 急停或 WASD 驾驶
        if key == KEY["Key_Escape"] and in_input:
            if et == EV_KEY_PRESS:
                target.clearFocus()
                self.setFocus()
            return True
        # 正在输入数字/文本时不劫持按键（涵盖 QSpinBox / QDoubleSpinBox 与 QLineEdit）
        if in_input:
            return False
        if key == KEY["Key_Space"]:
            if et == EV_KEY_PRESS and not ev.isAutoRepeat():
                self._on_stop()
            return True
        # 任意右侧 Tab 均支持 WASD 驾驶（受 4 重保护：勾选启用、非输入框、Drive 页、非 OwnerVision）
        kb_active = (
            self.chk_kb.isChecked()
            and self.stack_drive.currentIndex() == 0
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

    # ------------------------------------------------------------------ 按钮回调
    def _refresh_ports(self, prefer: str = "") -> None:
        options, selected = build_port_options(
            self.gs.refresh_ports(),
            prefer=prefer,
            last_port=self._last_saved_port,
        )
        self.cmb_port.clear()
        for p in options:
            self.cmb_port.addItem(p)
        if selected:
            idx = self.cmb_port.findText(selected)
            if idx >= 0:
                self.cmb_port.setCurrentIndex(idx)
            else:
                self.cmb_port.setEditText(selected)

    def _reset_session_ui_cache(self) -> None:
        self._last_media_seq = 0
        self._agent_synced_once = False
        self._last_has_video = None
        self._last_level_synced = None
        self._last_cl_synced = None
        self._last_tel_synced = None
        self._last_mode_id = -1
        self._last_caps_ui_key = None
        self.vision_canvas.clear_media()

    def _on_connect_serial(self) -> None:
        port = self.cmb_port.currentText().strip()
        if port.lower().startswith("udp://"):
            try:
                baud = int(self.cmb_baud.currentText().strip() or "115200")
            except ValueError:
                baud = 115200
        else:
            try:
                baud = int(self.cmb_baud.currentText().strip())
            except ValueError:
                self.gs.log("ERR", f"非法波特率: {self.cmb_baud.currentText()}")
                return
        if port:
            self._reset_session_ui_cache()
            # 独立后台线程建链（不塞进 _cmd_q），避免 /dev/rfcomm0 阻塞 open() 卡死断开取消与其余命令
            def _do_connect() -> None:
                try:
                    self.gs.connect_serial(port, baud)
                except Exception as exc:  # noqa: BLE001
                    self.gs.log("ERR", str(exc))

            threading.Thread(target=_do_connect, daemon=True, name="qt-connect").start()

    def _on_connect_demo(self) -> None:
        self._reset_session_ui_cache()
        self._drain_cmd_queue()
        self._safe(self.gs.connect_demo)

    def _on_disconnect(self) -> None:
        self._reset_drive_ui()
        self._drain_cmd_queue()
        self._reset_session_ui_cache()
        # 直接并发触发 disconnect()，立刻递增 client._conn_gen 取消阻塞中的 serial.Serial()
        def _do_disconnect() -> None:
            try:
                self.gs.disconnect()
            except Exception as exc:  # noqa: BLE001
                self.gs.log("ERR", str(exc))

        threading.Thread(target=_do_disconnect, daemon=True, name="qt-disconnect").start()

    def _reset_drive_ui(self) -> None:
        self._pending.pop("drive", None)
        self._pending.pop("wheel", None)
        self._keys.clear()
        self._set_silent(self.chk_hold, False, checked=True)
        self.pad.hold = False
        self.pad.recenter(notify=False)
        self._zero_wheels(send=False)
        self.lbl_out.setText("下发：T:+0 / S:+0")

    def _on_stop(self) -> None:
        self._reset_drive_ui()
        self._safe(self.gs.emergency_stop, urgent=True)

    def _on_center_steering(self) -> None:
        self._pending.pop("steer", None)
        for w, v in ((self.sp_str, 90), (self.sl_str, 90), (self.sp_pulse, 1500)):
            self._set_silent(w, v)
        self._safe(self.gs.center_steering)

    def _on_apply_autotune(self) -> None:
        snap = self.gs.snapshot()
        res = snap["autotune"].get("result")
        if not res:
            self.gs.log("WARN", "尚无 Auto-Tune 结果，请先运行一键整定")
            return
        # 先在 GUI 线程同步回显控件（兼容 nested best/model_left 契约与平铺键），再异步下发固件命令
        best = res.get("best") if isinstance(res.get("best"), dict) else res
        for sp, k in zip((self.sp_skp, self.sp_ski, self.sp_skd), ("kp", "ki", "kd")):
            if k in best:
                sp.setValue(int(round(best[k])))
        ml = res.get("model_left") if isinstance(res.get("model_left"), dict) else {}
        mr = res.get("model_right") if isinstance(res.get("model_right"), dict) else {}
        mpl = ml.get("max_pulses_50ms", res.get("max_pulses_l"))
        mpr = mr.get("max_pulses_50ms", res.get("max_pulses_r"))
        if mpl is not None:
            self.sp_mpl.setValue(int(round(mpl)))
        if mpr is not None:
            self.sp_mpr.setValue(int(round(mpr)))
        self._safe(self.gs.apply_autotune_to_firmware)

    def _on_export_go(self) -> None:
        code = self.gs.build_go_config_snippet()
        out = Path.cwd() / "exported_config.go.txt"
        try:
            out.write_text(code, encoding="utf-8")
        except OSError as exc:
            self.gs.log("ERR", f"写入 {out} 失败: {exc}")
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle(f"config.go 片段（已保存 {out.name}）")
        dlg.resize(600, 460)
        lay = QtWidgets.QVBoxLayout(dlg)
        ed = QtWidgets.QPlainTextEdit()
        ed.setPlainText(code)
        ed.setReadOnly(True)
        ed.setStyleSheet("font-family: monospace;")
        lay.addWidget(ed)
        btn_cp = QtWidgets.QPushButton("复制到剪贴板")
        btn_cp.clicked.connect(lambda: QtWidgets.QApplication.clipboard().setText(code))
        lay.addWidget(btn_cp)
        dlg.exec()

    def _on_export_csv(self) -> None:
        out = Path.cwd() / "telemetry_export.csv"
        try:
            n = self.gs.export_csv(str(out))
            self.gs.log("SYS", f"已保存 {n} 行遥测 -> {out}")
        except OSError as exc:
            self.gs.log("ERR", f"导出 CSV 失败: {exc}")

    # ------------------------------------------------------------------ 周期刷新
    @staticmethod
    def _set_label(lb: QtWidgets.QLabel, text: str, style: str) -> None:
        if lb.text() != text:
            lb.setText(text)
        if lb.styleSheet() != style:
            lb.setStyleSheet(style)

    def _refresh(self) -> None:
        if self._keys and not self.isActiveWindow():
            self._clear_keys()  # 失焦时不会收到 KeyRelease，主动归零

        snap = self.gs.snapshot()
        cur_port = str(snap.get("port") or "").strip()
        if (
            self._persist_settings
            and self._settings is not None
            and snap.get("connected")
            and not snap.get("demo_mode")
            and cur_port
            and cur_port != "DEMO"
            and cur_port != self._last_saved_port
        ):
            self._last_saved_port = cur_port
            try:
                self._settings.setValue("last_port", cur_port)
            except Exception:  # noqa: BLE001
                pass

        tel = snap["telemetry"]
        st = snap["stats"]
        at = snap["autotune"]
        vis = vision_ui_state(snap)
        caps = caps_ui_state(snap)
        is_udp = vis["is_udp"]
        has_vis = vis["has_vision"]
        has_det = vis["has_detector"]
        owner = vis["owner"]
        tmode = vis["track_mode"]
        vmode = vis["vision_mode"]
        vision_owned = vis["vision_owned"]

        # ---- 精简状态胶囊栏
        conn_tag = "DEMO" if snap["demo_mode"] else (snap["port"] or "未连接")
        tel_cnt = snap.get("telemetry_rx_count", 0)
        age = snap.get("telemetry_age_s")
        if not snap["connected"]:
            tel_pill = ("未连接", PILL_OFF)
        elif age is not None and age < 1.0:
            tel_pill = (f"{conn_tag} · 遥测正常", PILL_OK)
        elif age is not None:
            tel_pill = (f"{conn_tag} · 遥测中断 {age:.1f}s", PILL_BAD)
        else:
            tel_pill = (f"{conn_tag} · 等待遥测…", PILL_WARN)

        live = snap["connected"] and age is not None and age < 1.5
        mode_id = tel["mode"]
        fs_label = (
            f"FS:{tel.get('failsafe_reason_name', 'ON')}"
            if (tel["failsafe"] and tel.get("has_ext") and tel.get("failsafe_reason", 0) != 0)
            else "FAILSAFE!"
        )
        if not snap["connected"]:
            owner_pill = ("控制权 --", PILL_OFF)
        elif is_udp:
            if vision_owned:
                owner_pill = (f"VISION · {(vmode or 'track').upper()}", pill_style("#15803d", "#ffffff", "#22c55e"))
            elif has_vis:
                owner_pill = (f"PC · {(vmode or 'stream').upper()}", PILL_INFO)
            else:
                owner_pill = ("PC · 纯中继", PILL_INFO)
        else:
            owner_pill = ("控制权: PC", PILL_INFO)

        if not snap["connected"]:
            safety_pill = ("安全 --", PILL_OFF)
        elif tel["failsafe"]:
            safety_pill = (fs_label, PILL_BAD)
        elif tel["obstacle"]:
            safety_pill = ("障碍!", PILL_BAD)
        elif tel["avoiding"]:
            safety_pill = ("避障中", PILL_WARN)
        elif live:
            safety_pill = ("安全 OK", PILL_OK)
        else:
            safety_pill = ("安全 --", PILL_OFF)

        stalled = bool(tel.get("stalled")) if snap["connected"] else False
        hw_txt = (
            f"PS2{'✓' if tel['ps2_ok'] else '✗'} "
            f"IMU{'✓' if tel['imu_ok'] else '✗'} "
            f"CL{'✓' if snap['closed_loop'] else '✗'}"
            + (" STALL!" if stalled else "")
        )
        hw_sty = PILL_BAD if stalled else (PILL_OK if (live and tel["imu_ok"]) else (PILL_INFO if live else PILL_OFF))
        steer_txt, steer_sty, steer_tip = caps["steer_pill"]
        mode_pill = (
            (f"模式 {tel['mode_name']}", pill_style(MODE_COLORS.get(mode_id, "#334155")) if live else PILL_OFF)
            if snap["connected"] else ("模式 --", PILL_OFF)
        )
        arm_pill = (
            ("ARMED", pill_style("#15803d", "#ffffff", "#22c55e"))
            if (snap["connected"] and tel["armed"]) else ("DISARMED", PILL_OFF)
        )

        for key, txt, sty in (
            ("tel", *tel_pill),
            ("owner", *owner_pill),
            ("mode", *mode_pill),
            ("steer", steer_txt, steer_sty),
            ("arm", *arm_pill),
            ("safety", *safety_pill),
            ("hw", hw_txt, hw_sty),
        ):
            self._set_label(self.pill[key], txt, sty)
        if self.pill["steer"].toolTip() != steer_tip:
            self.pill["steer"].setToolTip(steer_tip)
        if self.pill["hw"].toolTip() != caps["summary_tip"]:
            self.pill["hw"].setToolTip(caps["summary_tip"])
        self.lbl_stats.setText(f"TX:{st['tx']}  RX:{st['rx']}  TEL:{tel_cnt}  ERR:{st['err']}")

        # ---- 单点权威权限横幅 + OwnerVision 边沿锁态
        level, text, drive_ok, tune_ok = permission_state(snap)
        self._set_label(self.banner_perm, text, BANNER_STYLES[level])
        if vision_owned != self._vision_owned:
            self._vision_owned = vision_owned
            if vision_owned:
                self._reset_drive_ui()
                self._pending.pop("gimbal", None)
            self.drive_controls.setEnabled(not vision_owned)
            self.lock_drive_bar.setVisible(vision_owned)
            self.btn_takeover_pc.setVisible(vision_owned)
            self.pad.update()
        if self.pad.live != drive_ok:
            self.pad.live = drive_ok
            self.pad.update()

        # ---- 固件能力微徽章、AK/AR 远程切换与防呆置灰矩阵
        caps_ui_key = (caps["known"], caps["mask"], caps["steer_strategy"], caps["can_switch_steer"], vision_owned, tune_ok)
        if caps_ui_key != self._last_caps_ui_key:
            self._last_caps_ui_key = caps_ui_key
            self.lbl_caps_unknown.setVisible(not caps["known"])
            for key, _bit, _label in CAP_BADGES:
                bdg = self._cap_badges[key]
                bdg.setVisible(caps["known"])
                if caps["known"]:
                    bdg.setStyleSheet(CAP_BADGE_ON if caps[key] else CAP_BADGE_OFF)

            can_sw = caps["can_switch_steer"]
            sw_tip = "" if can_sw else (
                "固件无 ch0 前轮舵机，固定差速" if not caps["steer_servo"]
                else "仅未武装或 Offboard（非视觉接管）且静止时可切换 AK/AR"
            )
            for btn, is_ak, active_qss in (
                (self.btn_steer_ak, True, "background-color: #0e7490; color: #ffffff; border: 2px solid #22d3ee; font-weight: 700;"),
                (self.btn_steer_ar, False, "background-color: #78350f; color: #fef3c7; border: 2px solid #f59e0b; font-weight: 700;"),
            ):
                btn.setEnabled(can_sw)
                btn.setToolTip(sw_tip)
                btn.setStyleSheet(active_qss if (caps["steer_servo"] and caps["steer_strategy"] is is_ak) else "")

            write_ok = not vision_owned
            steer_cmd_tip = "最近下发命令（24B 遥测无独立 ch0 回读）"
            self.steer_controls.setEnabled(caps["steer_servo"] and write_ok)
            if not caps["steer_servo"]:
                self.steer_controls.setToolTip("固件未装配 ch0 前轮舵机 (CAP_STEER_SERVO=0)")
            elif vision_owned:
                self.steer_controls.setToolTip("视觉追踪接管中，转向舵机写命令已锁定。" + steer_cmd_tip)
            else:
                self.steer_controls.setToolTip(steer_cmd_tip)
            self.gimbal_controls.setEnabled(caps["gimbal"] and not vision_owned)
            self.gimbal_controls.setToolTip(
                "固件未装配二维云台 (CAP_GIMBAL=0)" if not caps["gimbal"]
                else ("视觉追踪接管中，二维云台直控已锁定" if vision_owned else "")
            )
            self.sonar_controls.setEnabled(caps["sonar_servo"] and write_ok)
            self.sonar_controls.setToolTip(
                "固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)" if not caps["sonar_servo"]
                else ("视觉追踪接管中，声呐扫描写命令已锁定" if vision_owned else "")
            )
            for w in (self.sl_lvl, self.sp_lvl):
                w.setEnabled(write_ok)
            self.btn_yaw.setEnabled(caps["imu"] and write_ok)
            self.chk_cl.setEnabled(caps["encoders"] and write_ok)
            self.chk_tel.setEnabled(write_ok)
            for w in (self.sp_hkp, self.sp_hki, self.sp_hdb, self.btn_pid_heading):
                w.setEnabled(caps["imu"] and write_ok)
            for w in (self.sp_lkp, self.sp_lki, self.sp_lkd, self.btn_pid_line):
                w.setEnabled(caps["line"] and write_ok)
            for w in (self.sp_skp, self.sp_ski, self.sp_skd, self.btn_pid_speed, self.grp_enc, self.btn_ap_at):
                w.setEnabled(caps["encoders"] and write_ok)
            for mid, btn in self._mode_btns.items():
                btn.setEnabled(caps["mode_enabled"][mid] and not vision_owned)
            self.btn_link.setEnabled(caps["offboard"] and not vision_owned)
            self.btn_arm.setEnabled(caps["offboard"] and not vision_owned)

        # ---- 模式按钮高亮
        if mode_id != self._last_mode_id:
            self._last_mode_id = mode_id
            for mid, btn in self._mode_btns.items():
                btn.setStyleSheet(
                    f"background-color: {MODE_COLORS[mid]}; color: #ffffff; border: 2px solid #e2e8f0; font-weight: 700;"
                    if mid == mode_id else ""
                )

        # ---- 后端状态静默回写（不触发 TX）
        lvl = int(snap["level"])
        if lvl != self._last_level_synced and not self.sl_lvl.isSliderDown() and not self.sp_lvl.hasFocus() and "level" not in self._pending:
            self._last_level_synced = lvl
            for w in (self.sp_lvl, self.sl_lvl):
                self._set_silent(w, lvl)
        cl_val = bool(snap["closed_loop"])
        if cl_val != self._last_cl_synced:
            self._last_cl_synced = cl_val
            self._set_silent(self.chk_cl, cl_val, checked=True)
        tel_en = bool(snap.get("telemetry_enabled", True))
        if tel_en != self._last_tel_synced:
            self._last_tel_synced = tel_en
            self._set_silent(self.chk_tel, tel_en, checked=True)
        if not self.sp_pulse.hasFocus():
            self._set_silent(self.sp_pulse, int(snap.get("steer_pulse", 1500)))
        steer = int(snap.get("steer_angle", 90))
        if not self.sl_str.isSliderDown() and not self.sp_str.hasFocus() and "steer" not in self._pending:
            for w in (self.sp_str, self.sl_str):
                self._set_silent(w, steer)
        sonar = int(snap.get("sonar_angle", 90))
        if not self.sl_son.isSliderDown() and not self.sp_son.hasFocus() and "sonar" not in self._pending:
            for w in (self.sp_son, self.sl_son):
                self._set_silent(w, sonar)
        gy = int(tel.get("gimbal_yaw_deg", 0xFF))
        gp = int(tel.get("pitch_deg", 0xFF))
        if tel.get("has_ext") and tel.get("has_gimbal_yaw") and 0 <= gy <= 180 and 0 <= gp <= 180:
            self._set_label(self.lbl_gm_live, f"Y:{gy}° P:{gp}°", "color: #38bdf8; font-family: monospace; font-size: 12px;")
        else:
            self._set_label(self.lbl_gm_live, "Y:--° P:--°", "color: #94a3b8; font-family: monospace; font-size: 12px;")
        if tel.get("has_ext") and tel.get("has_gimbal_yaw") and "gimbal" not in self._pending:
            if 0 <= gy <= 180 and not self.sl_gm_y.isSliderDown() and not self.sp_gm_y.hasFocus():
                for w in (self.sp_gm_y, self.sl_gm_y):
                    self._set_silent(w, gy)
            if 0 <= gp <= 180 and not self.sl_gm_p.isSliderDown() and not self.sp_gm_p.hasFocus():
                for w in (self.sp_gm_p, self.sl_gm_p):
                    self._set_silent(w, gp)

        # ---- 3x2 数值卡
        dist = tel["distance_mm"]
        near = dist != 0xFFFF and dist < SONAR_STOP_MM
        self.card["dist"].setText("无回波" if dist == 0xFFFF else f"{dist} mm")
        dist_style = CARD_VAL_STYLE + ("color: #f87171;" if near else "color: #f8fafc;")
        if self.card["dist"].styleSheet() != dist_style:
            self.card["dist"].setStyleSheet(dist_style)
        self.card["yaw"].setText(f"{tel['yaw_deg']:+.2f}°")
        self.card["spd"].setText(f"{tel['speed_l']} / {tel['speed_r']}")
        lbits = "".join("●" if tel["line_mask"] & (1 << i) else "○" for i in range(5))
        err = line_error(tel["line_mask"])
        self.card["line"].setText(f"{lbits} {'--' if err is None else f'{err:+d}'}")
        line_style = CARD_VAL_STYLE + ("color: #fbbf24;" if tel.get("line_active") else "color: #f8fafc;")
        if self.card["line"].styleSheet() != line_style:
            self.card["line"].setStyleSheet(line_style)
        if tel.get("has_ext"):
            self.card["cmd"].setText(
                f"T:{tel['throttle']:+d}/{tel['turn']:+d} · P:{tel['pwm_l']:+d}/{tel['pwm_r']:+d}"
            )
        else:
            self.card["cmd"].setText(f"{tel['throttle']:+d} / {tel['turn']:+d}")
        ir = tel["ir_mask"]
        self.card["ir"].setText(f"{'■' if ir & 1 else '□'} {'■' if ir & 2 else '□'} · L{lvl}")

        # ---- 左栏自适应视口边沿切换（串口/Demo 隐藏三态条切底盘态势；UDP 有视觉切 FPV）
        has_video = vis["can_stream"]
        if self.vision_bar.isHidden() == has_video:
            self.vision_bar.setVisible(has_video)
        if has_video != self._last_has_video:
            self._last_has_video = has_video
            no_vid_tip = "需通过 udp:// 连接启用视觉插件的树莓派 car-agent"
            self.btn_view_fpv.setEnabled(has_video)
            self.btn_view_split.setEnabled(has_video)
            self.btn_view_fpv.setToolTip("" if has_video else no_vid_tip)
            self.btn_view_split.setToolTip("" if has_video else no_vid_tip)
            self._set_left_view("fpv" if has_video else "chassis", trigger_refresh=False)

        # ---- 按可见性刷新画布与波形（隐藏页不触发无效重绘）
        if self.chassis.isVisible():
            self.chassis.update_snapshot(snap if caps["steer_servo"] else {**snap, "steer_angle": 90})
        if not self._scope_paused and self.sc_spd.isVisible():
            h = snap["history"]
            self.sc_spd.set_series([("L", "#38bdf8", h["speed_l"]), ("R", "#34d399", h["speed_r"])])
            self.sc_dst.set_series([("Sonar", "#fbbf24", h["dist"])])
            self.sc_yaw.set_series([("Yaw", "#a78bfa", h["yaw"])])

        # ---- Auto-Tune
        self.lbl_tune.setText(at["status"])
        self.btn_at.setEnabled(caps["encoders"] and not at["running"] and not vision_owned)
        if at["curve_y"] and self.sc_tune.isVisible():
            self.sc_tune.set_series([("Step", "#14b8a6", at["curve_y"])], ref_y=at["curve_sp"])

        # ---- 视觉流与树莓派中枢状态刷新
        ag = (snap.get("agent") or {}) if is_udp else {}
        if is_udp:
            if not has_vis:
                self._set_label(
                    self.lbl_agent,
                    f"树莓派中枢已连接（{snap['port']}） · 当前控制权: {owner} · 视觉插件: 纯中继（未启用摄像头）",
                    BANNER_STYLES["off"],
                )
            elif not has_det:
                self._set_label(
                    self.lbl_agent,
                    f"树莓派中枢已连接（{snap['port']}） · 当前控制权: {owner} · 视觉形态: {vmode.upper()}（纯图传，未加载 ONNX 模型）",
                    BANNER_STYLES["warn"],
                )
            else:
                self._set_label(
                    self.lbl_agent,
                    f"树莓派中枢已连接（{snap['port']}） · 当前控制权: {owner} · 视觉形态: {vmode.upper()} · 跟踪: {tmode}",
                    BANNER_STYLES["ok"] if vmode == "track" else BANNER_STYLES["warn"],
                )
            if ag and has_det and not self._agent_synced_once:
                self._agent_synced_once = True
                if tmode in ("gimbal", "cascade", "chassis"):
                    self.cmb_tmode.setCurrentText(tmode)
                for sp, key in (
                    (self.sp_ykp, "yaw_kp"), (self.sp_ykd, "yaw_kd"),
                    (self.sp_pkp, "pitch_kp"), (self.sp_pkd, "pitch_kd"),
                ):
                    raw_val = ag.get(key)
                    if raw_val is not None:
                        try:
                            fval = float(raw_val)
                        except (TypeError, ValueError):
                            fval = float("nan")
                        if math.isfinite(fval):
                            sp.setValue(fval)
            if has_vis and self.vision_canvas.isVisible():
                mseq, mmeta, mjpeg = self.gs.latest_media()
                if mseq != self._last_media_seq:
                    self._last_media_seq = mseq
                    self.vision_canvas.update_media(mmeta, mjpeg)
        else:
            self._set_label(
                self.lbl_agent,
                "未通过 udp:// 连接树莓派 car-agent（直连串口或 Demo 模式下请切换至左侧「固件 PID 与 Auto-Tune」）",
                BANNER_STYLES["off"],
            )

        # 三态按钮权威高亮与置灰矩阵（持续跟随服务端快照，不被 _agent_synced_once 挡住）
        vis_ui_key = (is_udp, has_vis, has_det, vmode)
        if vis_ui_key != self._last_vision_ui_key:
            self._last_vision_ui_key = vis_ui_key
            can_stream = vis["can_stream"]
            can_detect = vis["can_detect"]
            no_udp_tip = "仅通过 udp:// 连接树莓派 car-agent 且启用视觉插件时可用"
            no_det_tip = "未加载 ONNX 模型（需使用 -model 启动 car-agent）"
            for mk, btn in self._vision_mode_btns.items():
                enabled = can_stream if mk == "stream" else can_detect
                btn.setEnabled(enabled)
                btn.setToolTip("" if enabled else (no_det_tip if can_stream else no_udp_tip))
                btn.setStyleSheet(
                    f"background-color: {VISION_MODE_COLORS[mk]}; color: #ffffff; border: 2px solid #e2e8f0; font-weight: 700;"
                    if (can_stream and mk == vmode) else ""
                )
            det_tip = "" if can_detect else (no_det_tip if can_stream else no_udp_tip)
            for b in (self.btn_rst_tr, self.btn_rst_tr_tune, self.btn_apply_vis):
                b.setEnabled(can_detect)
                b.setToolTip(det_tip)

        # ---- 日志（单调 log_seq 驱动，200 条环形缓冲满后依旧刷新）
        flt = self.cmb_log.currentText()
        seq = snap.get("log_seq", 0)
        if seq != self._last_log_seq or flt != self._last_log_filter:
            self._last_log_seq = seq
            self._last_log_filter = flt
            logs = snap.get("logs") or []
            if flt != "ALL":
                logs = [x for x in logs if x.get("tag") == flt]
            self.txt_log.setPlainText("\n".join(f"[{x['ts']:>8.2f}s] {x['tag']:<4} {x['msg']}" for x in logs))
            if self.chk_autoscroll.isChecked():
                sb = self.txt_log.verticalScrollBar()
                sb.setValue(sb.maximum())

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt API
        self._timer.stop()
        self._flush_timer.stop()
        self._drain_cmd_queue()
        self._cmd_stop.set()
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.removeEventFilter(self)
            try:
                app.focusChanged.disconnect(self._on_focus_changed)
            except Exception:  # noqa: BLE001
                pass
        if self._cmd_worker.is_alive() and threading.current_thread() is not self._cmd_worker:
            self._cmd_worker.join(timeout=0.3)
        try:
            self.gs.emergency_stop()
        except Exception:  # noqa: BLE001
            pass
        self.gs.close()
        super().closeEvent(event)


def main() -> None:
    ap = argparse.ArgumentParser(description="TinyGo STM32 原生 Qt 桌面上位机")
    ap.add_argument("--demo", action="store_true", help="启动即进入离线 Demo 仿真模式")
    ap.add_argument("--port", default="", help="启动即连接端点（串口如 /dev/rfcomm0，或树莓派中继如 udp://192.168.1.50:9000）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率")
    args = ap.parse_args()

    gs = GroundStation()
    if args.port:
        try:
            gs.connect_serial(args.port, args.baud)
        except Exception as exc:  # noqa: BLE001
            print(f"[WARN] 启动连接 {args.port} 失败: {exc}")
    elif args.demo:
        gs.connect_demo()

    app = QtWidgets.QApplication(sys.argv)
    win = QtGroundStationWindow(
        gs,
        initial_port=args.port,
        initial_baud=args.baud,
        persist_settings=not args.demo,
    )
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
