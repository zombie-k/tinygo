#!/usr/bin/env python3
"""
host/desktop/dashboard_qt.py — TinyGo STM32 原生 Qt 桌面上位机（PySide6 / PyQt5 双兼容）

设计原则：界面上每一个控件都 1:1 对应固件真实存在的协议命令与权限规则
（firmware/comm + pkg/protocol），不做“OK 但无动作”的假按钮。

界面架构：
  顶部栏   ：串口/波特率/Demo 连接 + Offboard+Arm / ARM / DISARM / 红色急停（Space）
  状态横幅 ：遥测健康度、模式、ARMED、FAILSAFE、AVOID、OBSTACLE、LINK、PS2、IMU、闭环、
             当前固件权限（PERM_DRIVE / PERM_TUNE）+ TX/RX/TEL/ERR 计数
  左栏     ：2D 底盘态势图（声呐云台扇区 + 350mm 停车环、前轮转向偏角、5 路循迹 LED +
             加权误差条、左右红外灯、轮速柱、偏航罗盘、避障/障碍告警光晕）+ 6 张数值卡
  右侧 Tab ：
    1. 驾驶与执行器：四模式切换（随遥测高亮）、Drive 弹簧回中虚拟摇杆 + WASD/方向键
       按住驾驶 / Wheel 左右轮独立直控（极性与编码器台架标定）、Level、转向舵机
       角度/脉宽(µs)/回中、声呐云台角度 + 预设、闭环/遥测开关、IMU 清零、Ping+同步
    2. 实时示波器：轮速 L/R、超声距离（350mm 参考线）、IMU 偏航，可暂停、导出 CSV
    3. PID 与标定：航向 PI(0x08) / 循迹 PID(0x03) / 速度 PID(0x05) + 编码器量程
       MaxPulses(0x07) + 闭环(0x06) + 一键 Auto-Tune + 导出 config.go 片段
    4. 协议日志  ：基于单调 log_seq 的实时日志（不会在 200 条后冻结）+ 标签过滤

安全要点：
  - 所有滑条/摇杆写入经 60ms 合并节流（同一 key 只发最新值），避免 STM32 8 槽 Mailbox 溢出；
    摇杆松手/急停的“归零”立即下发，不经节流。
  - 键盘驾驶只在勾选启用、焦点不在输入框时生效；松键自动归零，忽略 autoRepeat；
    窗口失焦时自动清零。
  - 驾驶命令仅在固件 Offboard+Armed 下生效（150ms 保活，固件 500ms 超时停车）；
    调参/舵机仅在未武装或 Offboard 下生效，否则固件返回 BUSY。

用法（Ubuntu 推荐直接用系统 python3-pyqt5）：
  /usr/bin/python3 host/desktop/dashboard_qt.py --demo
  /usr/bin/python3 host/desktop/dashboard_qt.py --port /dev/rfcomm0 --baud 115200
"""

from __future__ import annotations

import argparse
import sys
import queue
import threading
from pathlib import Path
from typing import Callable, Dict, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ground_station import GroundStation  # noqa: E402


from ui.qt_compat import (  # noqa: E402
    DRIVE_KEYS, EV_KEY_PRESS, EV_KEY_RELEASE,
    Horizontal, KEY, NoFocus,
    QT_BINDING, QtCore, QtWidgets,
)
from ui.styles import (  # noqa: E402
    BANNER_STYLES, CARD_VAL_STYLE, DARK_QSS,
    MODE_COLORS, PILL_BAD, PILL_INFO, PILL_OFF, PILL_OK,
    PILL_WARN, SEND_COALESCE_MS, SONAR_STOP_MM, line_error, permission_state, pill_style,
)
from ui.tabs import TabsBuilderMixin  # noqa: E402
from ui.widgets import ChassisCanvas  # noqa: E402


class QtGroundStationWindow(TabsBuilderMixin, QtWidgets.QMainWindow):
    def __init__(self, gs: GroundStation, initial_port: str = "", initial_baud: int = 115200) -> None:
        super().__init__()
        self.gs = gs
        self.setWindowTitle(f"TinyGo STM32 上位机 · {QT_BINDING}")
        self.resize(1440, 900)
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
        self._last_mode_id = -1                            # 上次高亮显示的固件模式号（避免重复改按钮样式）
        self._last_level_synced: Optional[int] = None      # 上次从 24B 遥测反向同步到 UI 滑条的速度档值
        self._scope_paused = False                         # 实时示波器暂停刷新开关

        self._build_ui(initial_port, initial_baud)
        self.pad.setFocus()  # 启动时不要把焦点留在可编辑串口框里，否则键盘驾驶被屏蔽

        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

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
        v.setContentsMargins(10, 6, 10, 6)
        v.setSpacing(1)
        k = QtWidgets.QLabel(label)
        k.setStyleSheet("color: #94a3b8; font-size: 11px; background: transparent;")
        val = QtWidgets.QLabel(init_val)
        val.setStyleSheet(CARD_VAL_STYLE + "color: #f8fafc;")
        v.addWidget(k)
        v.addWidget(val)
        return box, val

    @staticmethod
    def _make_slider_pair(lo: int, hi: int, init: int, on_val: Callable[[int], None]):
        sl = QtWidgets.QSlider(Horizontal)
        sl.setRange(lo, hi)
        sl.setValue(init)
        sp = QtWidgets.QSpinBox()
        sp.setRange(lo, hi)
        sp.setValue(init)
        sp.setFixedWidth(78)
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
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(8)

        # ---- 顶部：连接 + 安全
        top = QtWidgets.QHBoxLayout()
        top.setSpacing(8)
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setEditable(True)
        self.cmb_port.setMinimumWidth(210)
        self.cmb_port.setToolTip("直连串口（如 /dev/ttyUSB0、/dev/rfcomm0）或树莓派中继（如 udp://192.168.1.50:9000）")
        self._refresh_ports(initial_port)
        self.cmb_baud = QtWidgets.QComboBox()
        for b in (9600, 57600, 115200, 230400, 460800, 921600):
            self.cmb_baud.addItem(str(b))
        self.cmb_baud.setEditable(True)
        self.cmb_baud.setCurrentText(str(initial_baud))
        self.cmb_baud.setFixedWidth(96)

        btn_ref = self._make_btn("刷新", lambda: self._refresh_ports(self.cmb_port.currentText()))
        self.btn_conn = self._make_btn("连接", self._on_connect_serial, "btnPrimary")
        btn_demo = self._make_btn("Demo 仿真", self._on_connect_demo)
        btn_disc = self._make_btn("断开", self._on_disconnect)

        btn_link = self._make_btn(
            "Offboard + Arm", lambda: self._safe(self.gs.enter_link_and_arm), "btnPrimary",
            "SetMode(Offboard) → SetReady(1) → 开启 150ms SetDrive 保活",
        )
        btn_arm = self._make_btn(
            "ARM", lambda: self._safe(lambda: self.gs.set_ready(True)), "btnArm",
            "System.SetReady(1)：固件仅在 Offboard 模式下接受",
        )
        btn_disarm = self._make_btn(
            "DISARM", lambda: self._safe(lambda: self.gs.set_ready(False)),
            tip="System.SetReady(0)：解除武装（解除后允许调参）",
        )
        btn_stop = self._make_btn("急停 STOP  (Space)", self._on_stop, "btnStop", no_focus=True)

        top.addWidget(QtWidgets.QLabel("端点"))
        for w in (self.cmb_port, self.cmb_baud, btn_ref, self.btn_conn, btn_demo, btn_disc):
            top.addWidget(w)
        top.addStretch(1)
        for w in (btn_link, btn_arm, btn_disarm, btn_stop):
            top.addWidget(w)
        root.addLayout(top)

        # ---- 状态横幅
        pills = QtWidgets.QHBoxLayout()
        pills.setSpacing(6)
        self.pill: Dict[str, QtWidgets.QLabel] = {}
        for key, txt in (("tel", "未连接"), ("mode", "模式 --"), ("arm", "DISARMED"), ("fs", "FAILSAFE"),
                         ("avoid", "AVOID"), ("obs", "OBSTACLE"), ("link", "LINK"), ("ps2", "PS2"),
                         ("imu", "IMU"), ("cl", "闭环"), ("drv", "UART 驾驶")):
            lb = QtWidgets.QLabel(txt)
            lb.setStyleSheet(PILL_OFF)
            if key == "tel":
                lb.setMinimumWidth(280)
            pills.addWidget(lb)
            self.pill[key] = lb
        pills.addStretch(1)
        self.lbl_stats = QtWidgets.QLabel("TX:0  RX:0  TEL:0  ERR:0")
        self.lbl_stats.setStyleSheet("color: #94a3b8; font-family: monospace; font-size: 12px;")
        pills.addWidget(self.lbl_stats)
        root.addLayout(pills)

        # ---- 主体：左态势 + 右 Tab（可拖动分隔）
        split = QtWidgets.QSplitter(Horizontal)
        root.addWidget(split, 1)

        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(8)
        grp_car = QtWidgets.QGroupBox("底盘实时态势")
        vc = QtWidgets.QVBoxLayout(grp_car)
        self.chassis = ChassisCanvas()
        vc.addWidget(self.chassis, 1)
        lv.addWidget(grp_car, 1)

        cards = QtWidgets.QGridLayout()
        cards.setSpacing(6)
        self.card: Dict[str, QtWidgets.QLabel] = {}
        for i, (key, label) in enumerate((("dist", "超声距离"), ("yaw", "IMU 偏航"), ("spd", "轮速 L / R (cps)"),
                                          ("line", "循迹 / 误差"), ("cmd", "遥测油门 / 转向"), ("ir", "红外 L / R · Level"))):
            box, val = self._make_metric_card(label)
            cards.addWidget(box, i // 2, i % 2)
            self.card[key] = val
        lv.addLayout(cards)
        split.addWidget(left)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self._build_tab_drive(), "驾驶与执行器")
        self.tabs.addTab(self._build_tab_vision(), "视觉与树莓派")
        self.tabs.addTab(self._build_tab_scope(), "实时示波器")
        self.tabs.addTab(self._build_tab_pid(), "PID 与标定")
        self.tabs.addTab(self._build_tab_log(), "协议日志")
        split.addWidget(self.tabs)
        split.setStretchFactor(0, 4)
        split.setStretchFactor(1, 6)
        split.setSizes([520, 900])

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

    def _safe(self, fn: Callable[[], None], *, urgent: bool = False) -> None:
        """异步调度地面站命令：urgent=True（急停）绕过积压队列立即起线程执行。"""
        if urgent:
            # 急停清空待发普通命令，防止排队旧驾驶在急停后补发
            while True:
                try:
                    self._cmd_q.get_nowait()
                except queue.Empty:
                    break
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
        self.lbl_out.setText(f"下发：油门 {throttle:+d} / 转向 {turn:+d}")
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

    def eventFilter(self, obj, ev) -> bool:  # noqa: N802 - Qt API
        et = ev.type()
        if et not in (EV_KEY_PRESS, EV_KEY_RELEASE):
            return False
        # 每个按键事件只处理一次：只认当前焦点控件（或无焦点时的主窗口）作为接收者
        target = QtWidgets.QApplication.focusWidget() or self
        if obj is not target or not self.isActiveWindow():
            return False
        # 正在输入数字/文本时不劫持按键（涵盖 QSpinBox / QDoubleSpinBox 与 QLineEdit）
        if isinstance(target, (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit)):
            return False
        key = ev.key()
        if key == KEY["Key_Space"]:
            if et == EV_KEY_PRESS and not ev.isAutoRepeat():
                self._on_stop()
            return True
        action = DRIVE_KEYS.get(key)
        kb_active = self.chk_kb.isChecked() and self.tabs.currentIndex() == 0 and self.stack_drive.currentIndex() == 0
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
        ports = self.gs.refresh_ports()
        self.cmb_port.clear()
        for p in ports:
            self.cmb_port.addItem(p)
        if prefer:
            idx = self.cmb_port.findText(prefer)
            if idx < 0:
                self.cmb_port.addItem(prefer)
                idx = self.cmb_port.findText(prefer)
            self.cmb_port.setCurrentIndex(idx)

    def _on_connect_serial(self) -> None:
        port = self.cmb_port.currentText().strip()
        try:
            baud = int(self.cmb_baud.currentText().strip())
        except ValueError:
            self.gs.log("ERR", f"非法波特率: {self.cmb_baud.currentText()}")
            return
        if port:
            self._last_media_seq = 0
            self._agent_synced_once = False
            self.vision_canvas.clear_media()
            # 异步建链：避免 /dev/rfcomm0 阻塞 open() 冻结 Qt GUI 主线程与 Space 急停响应
            threading.Thread(
                target=lambda: self._safe(lambda: self.gs.connect_serial(port, baud)),
                daemon=True,
                name="qt-connect",
            ).start()

    def _on_connect_demo(self) -> None:
        self._last_media_seq = 0
        self._agent_synced_once = False
        self.vision_canvas.clear_media()
        self._safe(self.gs.connect_demo)

    def _on_disconnect(self) -> None:
        self._reset_drive_ui()
        self._last_media_seq = 0
        self._agent_synced_once = False
        self.vision_canvas.clear_media()
        threading.Thread(
            target=lambda: self._safe(self.gs.disconnect),
            daemon=True,
            name="qt-disconnect",
        ).start()

    def _reset_drive_ui(self) -> None:
        self._pending.pop("drive", None)
        self._pending.pop("wheel", None)
        self._keys.clear()
        self.chk_hold.setChecked(False)
        self.pad.recenter(notify=False)
        self._zero_wheels(send=False)
        self.lbl_out.setText("下发：油门 +0 / 转向 +0")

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
        # 先在 GUI 线程同步回显控件，再异步下发固件命令
        for sp, k in zip((self.sp_skp, self.sp_ski, self.sp_skd), ("kp", "ki", "kd")):
            if k in res:
                sp.setValue(int(round(res[k])))
        if "max_pulses_l" in res:
            self.sp_mpl.setValue(int(round(res["max_pulses_l"])))
        if "max_pulses_r" in res:
            self.sp_mpr.setValue(int(round(res["max_pulses_r"])))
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
        tel = snap["telemetry"]
        st = snap["stats"]
        at = snap["autotune"]
        self.chassis.update_snapshot(snap)

        # ---- 状态横幅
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
            else ("FAILSAFE!" if tel["failsafe"] else "FAILSAFE")
        )
        for key, txt, sty in (
            ("tel", *tel_pill),
            ("mode", f"模式 {tel['mode_name']}", pill_style(MODE_COLORS.get(mode_id, "#334155")) if live else PILL_OFF),
            ("arm", "ARMED" if tel["armed"] else "DISARMED", pill_style("#15803d", "#ffffff", "#22c55e") if tel["armed"] else PILL_OFF),
            ("fs", fs_label, PILL_BAD if tel["failsafe"] else PILL_OFF),
            ("avoid", "避障中" if tel["avoiding"] else "AVOID", PILL_WARN if tel["avoiding"] else PILL_OFF),
            ("obs", "障碍!" if tel["obstacle"] else "OBSTACLE", PILL_BAD if tel["obstacle"] else PILL_OFF),
            ("link", "LINK", PILL_OK if tel["link_ok"] else PILL_OFF),
            ("ps2", "PS2 在线" if tel["ps2_ok"] else "PS2 离线", PILL_OK if tel["ps2_ok"] else PILL_OFF),
            ("imu", "IMU OK" if tel["imu_ok"] else "IMU OFF", PILL_OK if tel["imu_ok"] else PILL_OFF),
            ("cl", "闭环 ON" if snap["closed_loop"] else "闭环 OFF", PILL_INFO if snap["closed_loop"] else PILL_OFF),
            ("drv", "UART 驾驶 ON" if snap["uart_drive"] else "UART 驾驶 OFF", PILL_OK if snap["uart_drive"] else PILL_OFF),
        ):
            self._set_label(self.pill[key], txt, sty)
        self.lbl_stats.setText(f"TX:{st['tx']}  RX:{st['rx']}  TEL:{tel_cnt}  ERR:{st['err']}")

        # ---- 权限横幅
        level, text, drive_ok, _ = permission_state(snap)
        style = BANNER_STYLES[level]
        for bn in (self.banner_drive, self.banner_tune):
            self._set_label(bn, text, style)
        if self.pad.live != drive_ok:
            self.pad.live = drive_ok
            self.pad.update()

        # ---- 模式按钮高亮
        if mode_id != self._last_mode_id:
            self._last_mode_id = mode_id
            for mid, btn in self._mode_btns.items():
                btn.setStyleSheet(
                    f"background-color: {MODE_COLORS[mid]}; color: #ffffff; border: 2px solid #e2e8f0; font-weight: 700;"
                    if mid == mode_id else ""
                )

        # ---- 后端状态回写（不触发 TX）
        lvl = int(snap["level"])
        if lvl != self._last_level_synced:
            self._last_level_synced = lvl
            if not self.sl_lvl.isSliderDown() and not self.sp_lvl.hasFocus() and "level" not in self._pending:
                for w in (self.sp_lvl, self.sl_lvl):
                    self._set_silent(w, lvl)
        for chk in (self.chk_cl, self.chk_cl2):
            self._set_silent(chk, bool(snap["closed_loop"]), checked=True)
        self._set_silent(self.chk_tel, bool(snap.get("telemetry_enabled", True)), checked=True)
        if not self.sp_pulse.hasFocus():
            self._set_silent(self.sp_pulse, int(snap.get("steer_pulse", 1500)))
        steer = int(snap.get("steer_angle", 90))
        if not self.sl_str.isSliderDown() and not self.sp_str.hasFocus() and "steer" not in self._pending:
            for w in (self.sp_str, self.sl_str):
                self._set_silent(w, steer)

        # ---- 数值卡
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
        if tel.get("has_ext"):
            self.card["cmd"].setText(
                f"T:{tel['throttle']:+d}/{tel['turn']:+d} · PWM:{tel['pwm_l']:+d}/{tel['pwm_r']:+d}"
            )
        else:
            self.card["cmd"].setText(f"{tel['throttle']:+d} / {tel['turn']:+d}")
        ir = tel["ir_mask"]
        self.card["ir"].setText(f"{'■' if ir & 1 else '□'} {'■' if ir & 2 else '□'} · L{lvl}")

        # ---- 波形
        if not self._scope_paused:
            h = snap["history"]
            self.sc_spd.set_series([("L", "#38bdf8", h["speed_l"]), ("R", "#34d399", h["speed_r"])])
            self.sc_dst.set_series([("Sonar", "#fbbf24", h["dist"])])
            self.sc_yaw.set_series([("Yaw", "#a78bfa", h["yaw"])])

        # ---- Auto-Tune
        self.lbl_tune.setText(at["status"])
        self.btn_at.setEnabled(not at["running"])
        if at["curve_y"]:
            self.sc_tune.set_series([("Step", "#14b8a6", at["curve_y"])], ref_y=at["curve_sp"])

        # ---- 视觉流与树莓派中枢状态刷新
        is_udp = bool(snap.get("is_udp"))
        ag = (snap.get("agent") or {}) if is_udp else {}
        has_vis = bool(ag.get("has_vision", False))
        has_det = bool(ag.get("has_detector", False))
        owner = str(ag.get("owner") or "--")
        tmode = str(ag.get("track_mode") or "--")
        vmode = str(ag.get("vision_mode") or "").lower()
        if is_udp and has_vis and not vmode:
            vmode = "track" if owner == "vision" else ("detect" if has_det else "stream")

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
                    if ag.get(key) is not None:
                        sp.setValue(float(ag[key]))
            mseq, mmeta, mjpeg = self.gs.latest_media()
            if mseq != self._last_media_seq:
                self._last_media_seq = mseq
                self.vision_canvas.update_media(mmeta, mjpeg)
        else:
            self._set_label(
                self.lbl_agent,
                "未通过 udp:// 连接树莓派 car-agent（直连串口或 Demo 模式下可在本页下方直测二维云台）",
                BANNER_STYLES["off"],
            )

        # 三态按钮权威高亮与置灰矩阵（持续跟随服务端快照，不被 _agent_synced_once 挡住）
        vis_ui_key = (is_udp, has_vis, has_det, vmode)
        if vis_ui_key != self._last_vision_ui_key:
            self._last_vision_ui_key = vis_ui_key
            can_stream = is_udp and has_vis
            can_detect = is_udp and has_vis and has_det
            no_udp_tip = "仅通过 udp:// 连接树莓派 car-agent 且启用视觉插件时可用"
            no_det_tip = "未加载 ONNX 模型（需使用 -model 启动 car-agent）"
            mode_colors = {"stream": "#0284c7", "detect": "#d97706", "track": "#16a34a"}
            for mk, btn in self._vision_mode_btns.items():
                enabled = can_stream if mk == "stream" else can_detect
                btn.setEnabled(enabled)
                btn.setToolTip("" if enabled else (no_det_tip if can_stream else no_udp_tip))
                btn.setStyleSheet(
                    f"background-color: {mode_colors[mk]}; color: #ffffff; border: 2px solid #e2e8f0; font-weight: 700;"
                    if (can_stream and mk == vmode) else ""
                )
            det_tip = "" if can_detect else (no_det_tip if can_stream else no_udp_tip)
            self.btn_rst_tr.setEnabled(can_detect)
            self.btn_rst_tr.setToolTip(det_tip)
            self.btn_apply_vis.setEnabled(can_detect)
            self.btn_apply_vis.setToolTip(det_tip)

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
        self._cmd_stop.set()
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.removeEventFilter(self)
        try:
            self.gs.emergency_stop()
        except Exception:  # noqa: BLE001
            pass
        self.gs.close()
        super().closeEvent(event)


def main() -> None:
    ap = argparse.ArgumentParser(description="TinyGo STM32 原生 Qt 桌面上位机")
    ap.add_argument("--demo", action="store_true", help="启动即进入离线 Demo 仿真模式")
    ap.add_argument("--port", default="", help="启动即连接串口（如 /dev/rfcomm0）")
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
    win = QtGroundStationWindow(gs, initial_port=args.port, initial_baud=args.baud)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
