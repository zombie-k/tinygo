"""host/desktop/ui/tabs.py — 显式依赖注入的驾驶舱各面板控件（仅限 Qt 主线程，依赖 PySide6/PyQt5）。

统一约定：
  - PCA9685 通道语义全栈对齐：ch0 前轮转向 / ch1 声呐扫描 / ch2 云台 Yaw / ch3 云台 Pitch；
  - AkeMan 云台 Pitch 水平中位默认 75°（双轴回中按钮动态读取车型默认中位 AkeMan=75° / Arcade=80°）。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Dict, Tuple

from ui.gating import CAP_BADGES, SONAR_STOP_MM
from ui.qt_compat import Horizontal, NoFocus, QtWidgets, Vertical
from ui.theme import CAP_BADGE_OFF, CARD_VAL_STYLE, LOG_TAGS, MODE_LABELS
from ui.widgets import ChassisCanvas, JoystickPad, ScopeCanvas, VisionCanvas


def make_btn(text: str, slot: Callable, obj_name: str = "", tip: str = "", *, no_focus: bool = False) -> QtWidgets.QPushButton:
    btn = QtWidgets.QPushButton(text)
    if obj_name:
        btn.setObjectName(obj_name)
    if tip:
        btn.setToolTip(tip)
    if no_focus:
        btn.setFocusPolicy(NoFocus)
    btn.clicked.connect(lambda _=False: slot())
    return btn


def make_spin(lo: int, hi: int, val: int, width: int = 72) -> QtWidgets.QSpinBox:
    sp = QtWidgets.QSpinBox()
    sp.setRange(lo, hi)
    sp.setValue(val)
    sp.setMinimumWidth(width)
    return sp


def make_dspin(lo: float, hi: float, val: float) -> QtWidgets.QDoubleSpinBox:
    sp = QtWidgets.QDoubleSpinBox()
    sp.setRange(lo, hi)
    sp.setValue(val)
    sp.setMinimumWidth(78)
    return sp


def make_slider_pair(
    lo: int,
    hi: int,
    val: int,
    on_change: Callable[[int], None],
    *,
    spin_width: int = 68,
) -> Tuple[QtWidgets.QSlider, QtWidgets.QSpinBox]:
    sl = QtWidgets.QSlider(Horizontal)
    sl.setRange(lo, hi)
    sl.setValue(val)
    sp = make_spin(lo, hi, val, spin_width)
    sl.valueChanged.connect(sp.setValue)
    sp.valueChanged.connect(sl.setValue)
    sp.valueChanged.connect(on_change)
    return sl, sp


def make_chk(text: str, slot: Optional[Callable[[bool], None]] = None, *, checked: bool = False, tip: str = "") -> QtWidgets.QCheckBox:
    chk = QtWidgets.QCheckBox(text)
    if checked:
        chk.setChecked(True)
    if tip:
        chk.setToolTip(tip)
    if slot is not None:
        chk.toggled.connect(slot)
    return chk


def make_hint(text: str) -> QtWidgets.QLabel:
    lbl = QtWidgets.QLabel(text)
    lbl.setObjectName("hint")
    lbl.setWordWrap(True)
    return lbl


def make_metric_card(title: str) -> Tuple[QtWidgets.QFrame, QtWidgets.QLabel]:
    box = QtWidgets.QFrame()
    box.setObjectName("metricCard")
    lay = QtWidgets.QVBoxLayout(box)
    lay.setContentsMargins(8, 5, 8, 5)
    lay.setSpacing(2)
    t = QtWidgets.QLabel(title)
    t.setStyleSheet("color: #94a3b8; font-size: 11px; background: transparent;")
    v = QtWidgets.QLabel("--")
    v.setStyleSheet(CARD_VAL_STYLE + "color: #e6edf3;")
    lay.addWidget(t)
    lay.addWidget(v)
    return box, v


@dataclass
class CockpitActions:
    """主窗体注入各面板的显式回调集合（零隐式属性查找）。"""

    run_safe: Callable[[Callable], None]
    queue_coalesced: Callable[[str, Callable], None]
    set_left_view: Callable[[str], None]
    set_left_collapsed: Callable[[bool], None]
    on_vision_mode: Callable[[str], None]
    on_takeover_pc: Callable[[], None]
    on_reset_tracker: Callable[[], None]
    on_enter_offboard: Callable[[], None]
    on_set_mode: Callable[[int], None]
    on_set_steer_strategy: Callable[[bool], None]
    on_drive_page: Callable[[int], None]
    on_pad_change: Callable[[int, int, bool], None]
    on_hold_toggled: Callable[[bool], None]
    on_kb_toggled: Callable[[bool], None]
    on_wheel_change: Callable[[int, int], None]
    on_zero_wheels: Callable[[], None]
    on_level_change: Callable[[int], None]
    on_gimbal_change: Callable[[int, int], None]
    on_gimbal_center: Callable[[], None]
    on_steer_angle: Callable[[int], None]
    on_steer_pulse: Callable[[int], None]
    on_center_steering: Callable[[], None]
    on_sonar_angle: Callable[[int], None]
    on_closed_loop: Callable[[bool], None]
    on_telemetry_toggle: Callable[[bool], None]
    on_reset_yaw: Callable[[], None]
    on_ping_sync: Callable[[], None]
    on_export_csv: Callable[[], None]
    on_line_pid: Callable[[int, int, int], None]
    on_heading_pi: Callable[[int, int, int], None]
    on_speed_pid: Callable[[int, int, int], None]
    on_max_pulses: Callable[[int, int], None]
    on_start_autotune: Callable[[], None]
    on_apply_autotune: Callable[[], None]
    on_export_go: Callable[[], None]
    on_apply_vision_pd: Callable[[str, float, float, float, float], None]
    on_clear_logs: Callable[[], None]


class LeftStageWidget(QtWidgets.QWidget):
    """左栏：自适应 FPV / 2D 底盘视口 + 视觉三态条 + 3x2 遥测卡片。"""

    def __init__(self, actions: CockpitActions, parent=None) -> None:
        super().__init__(parent)
        lv = QtWidgets.QVBoxLayout(self)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(6)

        bar = QtWidgets.QHBoxLayout()
        bar.setSpacing(6)
        grp = QtWidgets.QButtonGroup(self)
        grp.setExclusive(True)
        self.view_btns: Dict[str, QtWidgets.QPushButton] = {}
        for key, label in (("fpv", "FPV 图传"), ("chassis", "底盘态势"), ("split", "上下分屏")):
            b = QtWidgets.QPushButton(label)
            b.setCheckable(True)
            b.setFocusPolicy(NoFocus)
            grp.addButton(b)
            b.clicked.connect(lambda _=False, k=key: actions.set_left_view(k))
            bar.addWidget(b)
            self.view_btns[key] = b
        self.view_btns["chassis"].setChecked(True)
        bar.addStretch(1)
        self.btn_collapse = make_btn("◀ 收起", lambda: actions.set_left_collapsed(True), tip="折叠左栏", no_focus=True)
        bar.addWidget(self.btn_collapse)
        lv.addLayout(bar)

        self.viewport_split = QtWidgets.QSplitter(Vertical)
        self.vision_canvas = VisionCanvas()
        self.chassis_canvas = ChassisCanvas()
        self.viewport_split.addWidget(self.vision_canvas)
        self.viewport_split.addWidget(self.chassis_canvas)
        self.vision_canvas.setVisible(False)
        lv.addWidget(self.viewport_split, 1)

        self.vision_bar = QtWidgets.QWidget()
        vb = QtWidgets.QHBoxLayout(self.vision_bar)
        vb.setContentsMargins(0, 0, 0, 0)
        vb.setSpacing(6)
        self.vision_mode_btns: Dict[str, QtWidgets.QPushButton] = {}
        for mkey, label in (("stream", "STREAM 纯图传"), ("detect", "DETECT 仅检测"), ("track", "TRACK 追踪")):
            btn = QtWidgets.QPushButton(label)
            btn.setFocusPolicy(NoFocus)
            btn.clicked.connect(lambda _=False, m=mkey: actions.on_vision_mode(m))
            self.vision_mode_btns[mkey] = btn
            vb.addWidget(btn, 1)
        self.btn_rst_tr = make_btn("复位跟踪", actions.on_reset_tracker, tip="复位树莓派视觉跟踪器", no_focus=True)
        vb.addWidget(self.btn_rst_tr)
        self.vision_bar.setVisible(False)
        lv.addWidget(self.vision_bar)

        cards = QtWidgets.QGridLayout()
        cards.setSpacing(6)
        self.cards: Dict[str, QtWidgets.QLabel] = {}
        for i, (key, label) in enumerate((
            ("dist", "超声距离"),
            ("yaw", "IMU 偏航 (CCW+)"),
            ("spd", "轮速 L/R (cps)"),
            ("line", "循迹 / 误差"),
            ("cmd", "油门/转向 · 机动"),
            ("ir", "红外 · 速度档"),
        )):
            box, val = make_metric_card(label)
            cards.addWidget(box, i // 3, i % 3)
            self.cards[key] = val
        lv.addLayout(cards)


class DriveTabWidget(QtWidgets.QScrollArea):
    """Tab 1：固件模式、能力徽章、底盘摇杆/双轮直控、ch0~ch3 舵机与云台。"""

    def __init__(self, actions: CockpitActions, *, default_pitch: int = 75, initial_level: int = 40, parent=None) -> None:
        super().__init__(parent)
        self.setWidgetResizable(True)
        page = QtWidgets.QWidget()
        page.setObjectName("scrollContent")
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(10, 8, 10, 8)
        lay.setSpacing(6)

        # 模式与能力条
        grp_m = QtWidgets.QGroupBox("固件模式（System.SetMode 0x10）")
        vm = QtWidgets.QVBoxLayout(grp_m)
        vm.setContentsMargins(6, 4, 6, 4)
        vm.setSpacing(5)
        hm = QtWidgets.QHBoxLayout()
        hm.setSpacing(6)
        self.mode_btns: Dict[int, QtWidgets.QPushButton] = {}
        for mid, label in MODE_LABELS.items():
            b = QtWidgets.QPushButton(label)
            b.setMinimumHeight(30)
            b.setFocusPolicy(NoFocus)
            if mid == 3:
                b.clicked.connect(lambda _=False: actions.on_enter_offboard())
            else:
                b.clicked.connect(lambda _=False, m=mid: actions.on_set_mode(m))
            hm.addWidget(b)
            self.mode_btns[mid] = b
        vm.addLayout(hm)

        cap_row = QtWidgets.QHBoxLayout()
        cap_row.setSpacing(4)
        cap_row.addWidget(make_hint("固件能力:"))
        self.lbl_caps_unknown = make_hint("待 Status 上报（兼容模式：控件开放）")
        cap_row.addWidget(self.lbl_caps_unknown)
        self.cap_badges: Dict[str, QtWidgets.QLabel] = {}
        for key, _bit, label in CAP_BADGES:
            bdg = QtWidgets.QLabel(label)
            bdg.setStyleSheet(CAP_BADGE_OFF)
            bdg.setVisible(False)
            cap_row.addWidget(bdg)
            self.cap_badges[key] = bdg
        cap_row.addStretch(1)
        vm.addLayout(cap_row)
        lay.addWidget(grp_m)

        # 底盘驾驶区
        self.grp_drive = QtWidgets.QGroupBox("底盘驾驶（Offboard + Armed 生效）")
        vd = QtWidgets.QVBoxLayout(self.grp_drive)
        vd.setContentsMargins(8, 6, 8, 6)
        vd.setSpacing(6)

        self.lock_drive_bar = QtWidgets.QFrame()
        self.lock_drive_bar.setObjectName("lockBar")
        hl = QtWidgets.QHBoxLayout(self.lock_drive_bar)
        hl.setContentsMargins(8, 5, 8, 5)
        lbl_lock = QtWidgets.QLabel("VISION 追踪接管中 — PC 底盘与二维云台直控已锁定")
        lbl_lock.setStyleSheet("color: #93c5fd; font-weight: 600; background: transparent;")
        lbl_lock.setWordWrap(True)
        btn_takeover = make_btn("一键切回 PC 接管", actions.on_takeover_pc, "btnTeal", no_focus=True)
        hl.addWidget(lbl_lock, 1)
        hl.addWidget(btn_takeover)
        self.lock_drive_bar.setVisible(False)
        vd.addWidget(self.lock_drive_bar)

        self.drive_controls = QtWidgets.QWidget()
        vdc = QtWidgets.QVBoxLayout(self.drive_controls)
        vdc.setContentsMargins(0, 0, 0, 0)
        vdc.setSpacing(6)

        sw = QtWidgets.QHBoxLayout()
        sw.setSpacing(6)
        grp_pg = QtWidgets.QButtonGroup(self.drive_controls)
        grp_pg.setExclusive(True)
        self.btn_page_drive = QtWidgets.QPushButton("Drive 摇杆 (0x01)")
        self.btn_page_wheel = QtWidgets.QPushButton("Wheel 双轮 (0x02)")
        for idx, b in enumerate((self.btn_page_drive, self.btn_page_wheel)):
            b.setCheckable(True)
            b.setFocusPolicy(NoFocus)
            grp_pg.addButton(b)
            b.clicked.connect(lambda _=False, i=idx: actions.on_drive_page(i))
            sw.addWidget(b, 1)
        self.btn_page_drive.setChecked(True)
        self.btn_steer_ak = make_btn("AK 阿克曼", lambda: actions.on_set_steer_strategy(True), no_focus=True)
        self.btn_steer_ar = make_btn("AR 差速", lambda: actions.on_set_steer_strategy(False), no_focus=True)
        sw.addWidget(self.btn_steer_ak)
        sw.addWidget(self.btn_steer_ar)
        vdc.addLayout(sw)

        self.stack_drive = QtWidgets.QStackedWidget()
        vdc.addWidget(self.stack_drive, 1)

        # Page 0: Drive 摇杆
        pg_drive = QtWidgets.QWidget()
        hd = QtWidgets.QHBoxLayout(pg_drive)
        hd.setContentsMargins(0, 2, 0, 0)
        hd.setSpacing(8)
        self.pad = JoystickPad()
        self.pad.on_change = actions.on_pad_change
        hd.addWidget(self.pad, 2)

        side = QtWidgets.QGridLayout()
        side.setVerticalSpacing(6)
        side.setHorizontalSpacing(6)
        self.chk_hold = make_chk("Hold 锁定", actions.on_hold_toggled, tip="松手不自动回中")
        self.chk_kb = make_chk("WASD / 方向键", actions.on_kb_toggled, checked=True)
        self.sp_scale = make_spin(10, 100, 60, 68)
        self.sp_scale.setSuffix(" %")
        self.sp_kb = make_spin(10, 100, 40, 68)
        self.sp_kb.setSuffix(" %")
        self.sl_lvl, self.sp_lvl = make_slider_pair(0, 90, initial_level, actions.on_level_change, spin_width=64)
        self.lbl_out = QtWidgets.QLabel("下发：T:+0 / S:+0")
        self.lbl_out.setStyleSheet("font-family: monospace; font-size: 13px; color: #fbbf24;")
        btn_zero = make_btn("归零", lambda: self.pad.recenter(notify=True), no_focus=True)

        chk_row = QtWidgets.QHBoxLayout()
        chk_row.addWidget(self.chk_hold)
        chk_row.addWidget(self.chk_kb)
        chk_row.addStretch(1)
        side.addLayout(chk_row, 0, 0, 1, 3)
        side.addWidget(QtWidgets.QLabel("摇杆限幅"), 1, 0)
        side.addWidget(self.sp_scale, 1, 1, 1, 2)
        side.addWidget(QtWidgets.QLabel("键盘力度"), 2, 0)
        side.addWidget(self.sp_kb, 2, 1, 1, 2)
        side.addWidget(QtWidgets.QLabel("速度档 Level"), 3, 0)
        side.addWidget(self.sl_lvl, 3, 1)
        side.addWidget(self.sp_lvl, 3, 2)
        side.addWidget(self.lbl_out, 4, 0, 1, 2)
        side.addWidget(btn_zero, 4, 2)
        side.addWidget(make_hint("前推正油门 / 右推正转向；Esc 退出输入框焦点。"), 5, 0, 1, 3)
        side.setRowStretch(6, 1)
        side_w = QtWidgets.QWidget()
        side_w.setLayout(side)
        hd.addWidget(side_w, 3)
        self.stack_drive.addWidget(pg_drive)

        # Page 1: Wheel 双轮
        pg_wheel = QtWidgets.QWidget()
        gw = QtWidgets.QGridLayout(pg_wheel)
        gw.setContentsMargins(0, 6, 0, 0)
        gw.setVerticalSpacing(10)
        self.sl_wl, self.sp_wl = make_slider_pair(-100, 100, 0, lambda _v: actions.on_wheel_change(self.sp_wl.value(), self.sp_wr.value()))
        self.sl_wr, self.sp_wr = make_slider_pair(-100, 100, 0, lambda _v: actions.on_wheel_change(self.sp_wl.value(), self.sp_wr.value()))
        self.chk_wlink = make_chk("左右联动（同值）", lambda on: on and self.sp_wr.setValue(self.sp_wl.value()))
        self.sp_wl.valueChanged.connect(lambda v: self.chk_wlink.isChecked() and self.sp_wr.setValue(v))
        btn_wzero = make_btn("两轮归零", actions.on_zero_wheels, no_focus=True)
        gw.addWidget(QtWidgets.QLabel("左轮 L (%)"), 0, 0)
        gw.addWidget(self.sl_wl, 0, 1)
        gw.addWidget(self.sp_wl, 0, 2)
        gw.addWidget(QtWidgets.QLabel("右轮 R (%)"), 1, 0)
        gw.addWidget(self.sl_wr, 1, 1)
        gw.addWidget(self.sp_wr, 1, 2)
        gw.addWidget(self.chk_wlink, 2, 1)
        gw.addWidget(btn_wzero, 2, 2)
        gw.setRowStretch(3, 1)
        self.stack_drive.addWidget(pg_wheel)
        vd.addWidget(self.drive_controls)
        lay.addWidget(self.grp_drive)

        # PCA9685 ch0~ch3 执行器区
        self.grp_actuators = QtWidgets.QGroupBox("舵机与二维云台（PCA9685 ch0~ch3）")
        va = QtWidgets.QVBoxLayout(self.grp_actuators)
        va.setContentsMargins(8, 6, 8, 6)
        va.setSpacing(6)

        # ch2 Yaw / ch3 Pitch（AkeMan 水平中位统一 75°）
        self.gimbal_controls = QtWidgets.QWidget()
        gg = QtWidgets.QGridLayout(self.gimbal_controls)
        gg.setContentsMargins(0, 0, 0, 0)
        gg.setVerticalSpacing(5)
        gg.setHorizontalSpacing(6)
        self.sl_gm_y, self.sp_gm_y = make_slider_pair(0, 180, 90, lambda _v: actions.on_gimbal_change(self.sp_gm_p.value(), self.sp_gm_y.value()))
        self.sl_gm_p, self.sp_gm_p = make_slider_pair(0, 180, default_pitch, lambda _v: actions.on_gimbal_change(self.sp_gm_p.value(), self.sp_gm_y.value()))
        self.btn_gm_mid = make_btn(f"云台水平回中 ({default_pitch}°/90°)", actions.on_gimbal_center, no_focus=True)
        self.lbl_gm_live = make_hint("Y:--° P:--°")
        self.lbl_gm_live.setStyleSheet("color: #94a3b8; font-family: monospace; font-size: 12px;")
        gg.addWidget(QtWidgets.QLabel("云台 Yaw (ch2)"), 0, 0)
        gg.addWidget(self.sl_gm_y, 0, 1)
        gg.addWidget(self.sp_gm_y, 0, 2)
        gg.addWidget(self.btn_gm_mid, 0, 3)
        gg.addWidget(QtWidgets.QLabel("云台 Pitch (ch3)"), 1, 0)
        gg.addWidget(self.sl_gm_p, 1, 1)
        gg.addWidget(self.sp_gm_p, 1, 2)
        gg.addWidget(self.lbl_gm_live, 1, 3)
        va.addWidget(self.gimbal_controls)

        # ch0 前轮转向
        self.steer_controls = QtWidgets.QWidget()
        g_str = QtWidgets.QGridLayout(self.steer_controls)
        g_str.setContentsMargins(0, 0, 0, 0)
        g_str.setVerticalSpacing(5)
        g_str.setHorizontalSpacing(6)
        self.sl_str, self.sp_str = make_slider_pair(0, 180, 90, actions.on_steer_angle)
        self.sp_pulse = make_spin(500, 2500, 1550, 82)
        self.sp_pulse.setSuffix(" µs")
        self.sp_pulse.setSingleStep(10)
        btn_pulse = make_btn("下发脉宽 (0x02)", lambda: actions.on_steer_pulse(self.sp_pulse.value()), no_focus=True)
        btn_center = make_btn("回中 (0x03)", actions.on_center_steering, no_focus=True)
        g_str.addWidget(QtWidgets.QLabel("前轮转向 (ch0·AkeMan)"), 0, 0)
        g_str.addWidget(self.sl_str, 0, 1)
        g_str.addWidget(self.sp_str, 0, 2)
        pulse_row = QtWidgets.QHBoxLayout()
        pulse_row.setSpacing(6)
        for w in (self.sp_pulse, btn_pulse, btn_center):
            pulse_row.addWidget(w)
        pulse_row.addStretch(1)
        g_str.addWidget(QtWidgets.QLabel("转向脉宽微调"), 1, 0)
        g_str.addLayout(pulse_row, 1, 1, 1, 2)
        va.addWidget(self.steer_controls)

        # ch1 声呐扫描
        self.sonar_controls = QtWidgets.QWidget()
        g_son = QtWidgets.QGridLayout(self.sonar_controls)
        g_son.setContentsMargins(0, 0, 0, 0)
        g_son.setVerticalSpacing(5)
        g_son.setHorizontalSpacing(6)
        self.sl_son, self.sp_son = make_slider_pair(0, 180, 90, actions.on_sonar_angle)
        g_son.addWidget(QtWidgets.QLabel("声呐扫描 (ch1)"), 0, 0)
        g_son.addWidget(self.sl_son, 0, 1)
        g_son.addWidget(self.sp_son, 0, 2)
        preset = QtWidgets.QHBoxLayout()
        preset.setSpacing(4)
        for ang in (0, 45, 90, 135, 180):
            b = make_btn(f"{ang}°", lambda a=ang: self.sp_son.setValue(a), no_focus=True)
            b.setFixedWidth(48)
            preset.addWidget(b)
        preset.addStretch(1)
        g_son.addWidget(QtWidgets.QLabel("声呐预设"), 1, 0)
        g_son.addLayout(preset, 1, 1, 1, 2)
        va.addWidget(self.sonar_controls)
        lay.addWidget(self.grp_actuators)

        # 底部快捷条
        act = QtWidgets.QHBoxLayout()
        act.setSpacing(8)
        self.chk_cl = make_chk("速度闭环 (0x06)", actions.on_closed_loop, checked=True)
        self.chk_tel = make_chk("10Hz 遥测 (0x12)", actions.on_telemetry_toggle, checked=True)
        self.btn_yaw = make_btn("IMU 偏航清零", actions.on_reset_yaw, no_focus=True)
        self.btn_ping = make_btn("Ping + 同步", actions.on_ping_sync, no_focus=True)
        act.addWidget(self.chk_cl)
        act.addWidget(self.chk_tel)
        act.addStretch(1)
        act.addWidget(self.btn_yaw)
        act.addWidget(self.btn_ping)
        lay.addLayout(act)
        lay.addStretch(1)
        self.setWidget(page)


class ScopeTabWidget(QtWidgets.QWidget):
    """Tab 2：实时 3 通道示波器 + 60s CSV 导出。"""

    def __init__(self, actions: CockpitActions, parent=None) -> None:
        super().__init__(parent)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(6)
        self.paused = False
        self.sc_spd = ScopeCanvas("轮速 Wheel Speed (counts/s)", -500, 500, ref_y=0.0)
        self.sc_dst = ScopeCanvas(f"超声距离 (mm)  [红虚线 = {SONAR_STOP_MM}mm]", 0, 2000, ref_y=float(SONAR_STOP_MM))
        self.sc_yaw = ScopeCanvas("IMU 偏航 Yaw (deg, CCW+)", -35, 35, ref_y=0.0)
        for sc in (self.sc_spd, self.sc_dst, self.sc_yaw):
            lay.addWidget(sc, 1)
        bar = QtWidgets.QHBoxLayout()
        self.chk_pause = make_chk("暂停波形", lambda on: setattr(self, "paused", bool(on)))
        btn_csv = make_btn("导出 60s 遥测 CSV", actions.on_export_csv)
        bar.addWidget(self.chk_pause)
        bar.addStretch(1)
        bar.addWidget(make_hint("显示最近 18s（180 点）；CSV 导出完整 60s 单套历史队列。"))
        bar.addWidget(btn_csv)
        lay.addLayout(bar)


class TuneTabWidget(QtWidgets.QWidget):
    """Tab 3：固件 PID / MaxPulses / 共享连接 Auto-Tune + UDP 视觉追踪 PD。"""

    def __init__(self, actions: CockpitActions, parent=None) -> None:
        super().__init__(parent)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(10, 8, 10, 8)
        lay.setSpacing(6)

        sw = QtWidgets.QHBoxLayout()
        sw.setSpacing(6)
        grp_sw = QtWidgets.QButtonGroup(self)
        grp_sw.setExclusive(True)
        self.btn_tune_fw = QtWidgets.QPushButton("固件 PID 与 Auto-Tune")
        self.btn_tune_vis = QtWidgets.QPushButton("视觉追踪 PD (UDP)")
        for idx, b in enumerate((self.btn_tune_fw, self.btn_tune_vis)):
            b.setCheckable(True)
            b.setFocusPolicy(NoFocus)
            grp_sw.addButton(b)
            b.clicked.connect(lambda _=False, i=idx: self.stack.setCurrentIndex(i))
            sw.addWidget(b, 1)
        self.btn_tune_fw.setChecked(True)
        lay.addLayout(sw)

        self.stack = QtWidgets.QStackedWidget()
        lay.addWidget(self.stack, 1)

        # 子页 A：固件 PID + Auto-Tune
        pg_fw = QtWidgets.QWidget()
        flay = QtWidgets.QVBoxLayout(pg_fw)
        flay.setContentsMargins(0, 2, 0, 0)
        flay.setSpacing(6)

        grp = QtWidgets.QGroupBox("三套固件 PID（RAM 生效，断电恢复 config.go 默认值）")
        pg = QtWidgets.QGridLayout(grp)
        pg.setVerticalSpacing(8)
        for c, t in enumerate(("控制环", "Kp", "Ki", "Kd / 死区(0.01°)", "")):
            lb = QtWidgets.QLabel(t)
            lb.setStyleSheet("color: #94a3b8;")
            pg.addWidget(lb, 0, c)

        self.sp_hkp, self.sp_hki, self.sp_hdb = make_spin(0, 5000, 85, 76), make_spin(0, 5000, 15, 76), make_spin(0, 2000, 150, 76)
        self.btn_pid_heading = make_btn(
            "下发航向 PI (0x08)", lambda: actions.on_heading_pi(self.sp_hkp.value(), self.sp_hki.value(), self.sp_hdb.value()), "btnTeal"
        )
        self.sp_lkp, self.sp_lki, self.sp_lkd = make_spin(0, 10000, 300, 76), make_spin(0, 10000, 0, 76), make_spin(0, 10000, 800, 76)
        self.btn_pid_line = make_btn(
            "下发循迹 PID (0x03)", lambda: actions.on_line_pid(self.sp_lkp.value(), self.sp_lki.value(), self.sp_lkd.value()), "btnPrimary"
        )
        self.sp_skp, self.sp_ski, self.sp_skd = make_spin(0, 10000, 750, 76), make_spin(0, 10000, 200, 76), make_spin(0, 10000, 0, 76)
        self.btn_pid_speed = make_btn(
            "下发速度 PID (0x05)", lambda: actions.on_speed_pid(self.sp_skp.value(), self.sp_ski.value(), self.sp_skd.value()), "btnPrimary"
        )
        for r, row_items in enumerate((
            ("Auto 航向保持 PI", self.sp_hkp, self.sp_hki, self.sp_hdb, self.btn_pid_heading),
            ("5 路循迹 Line PID", self.sp_lkp, self.sp_lki, self.sp_lkd, self.btn_pid_line),
            ("编码器速度 Speed PID", self.sp_skp, self.sp_ski, self.sp_skd, self.btn_pid_speed),
        ), start=1):
            pg.addWidget(QtWidgets.QLabel(row_items[0]), r, 0)
            for c, w in enumerate(row_items[1:], start=1):
                pg.addWidget(w, r, c)
        flay.addWidget(grp)

        self.grp_enc = QtWidgets.QGroupBox("编码器量程标定（SetMaxPulses 0x07：满速 50ms 脉冲数）")
        he = QtWidgets.QHBoxLayout(self.grp_enc)
        self.sp_mpl = make_spin(1, 65535, 422, 84)
        self.sp_mpr = make_spin(1, 65535, 418, 84)
        self.btn_mp = make_btn("下发 MaxPulses", lambda: actions.on_max_pulses(self.sp_mpl.value(), self.sp_mpr.value()), "btnPrimary")
        for w in (QtWidgets.QLabel("左 L"), self.sp_mpl, QtWidgets.QLabel("右 R"), self.sp_mpr, self.btn_mp):
            he.addWidget(w)
        he.addStretch(1)
        flay.addWidget(self.grp_enc)

        grp_at = QtWidgets.QGroupBox("速度环一键 Auto-Tune（复用当前连接 · 急停恒可用 · 固件 UptimeMs16 去抖）")
        vat = QtWidgets.QVBoxLayout(grp_at)
        bar = QtWidgets.QHBoxLayout()
        self.btn_at = make_btn("一键 Auto-Tune", actions.on_start_autotune, "btnTeal")
        self.btn_ap_at = make_btn("应用最优 PID + MaxPulses", actions.on_apply_autotune)
        self.btn_go = make_btn("导出 config.go 片段", actions.on_export_go)
        for w in (self.btn_at, self.btn_ap_at, self.btn_go):
            bar.addWidget(w)
        bar.addStretch(1)
        vat.addLayout(bar)
        self.lbl_tune = QtWidgets.QLabel("就绪")
        self.lbl_tune.setStyleSheet("color: #34d399; font-family: monospace;")
        self.lbl_tune.setWordWrap(True)
        vat.addWidget(self.lbl_tune)
        vat.addWidget(make_hint("直接复用当前连接（不中断遥测/FPV/急停），兼容串口/BT/UDP/Demo；未连接时运行离线仿真。"))
        self.sc_tune = ScopeCanvas("Auto-Tune 闭环阶跃响应", 0, 200)
        vat.addWidget(self.sc_tune, 1)
        flay.addWidget(grp_at, 1)
        self.stack.addWidget(pg_fw)

        # 子页 B：视觉追踪 PD
        pg_vis = QtWidgets.QWidget()
        vlay = QtWidgets.QVBoxLayout(pg_vis)
        vlay.setContentsMargins(0, 2, 0, 0)
        vlay.setSpacing(8)
        self.lbl_agent = QtWidgets.QLabel("未通过 udp:// 连接树莓派 car-agent")
        self.lbl_agent.setObjectName("banner")
        self.lbl_agent.setWordWrap(True)
        vlay.addWidget(self.lbl_agent)

        grp_v = QtWidgets.QGroupBox("树莓派视觉追踪 PD 参数（仅 UDP 加载检测模型时生效）")
        gv = QtWidgets.QGridLayout(grp_v)
        gv.setVerticalSpacing(8)
        gv.setHorizontalSpacing(8)
        self.cmb_tmode = QtWidgets.QComboBox()
        self.cmb_tmode.addItems(["gimbal", "cascade", "chassis"])
        self.sp_ykp = make_dspin(0, 200, 65.0)
        self.sp_ykd = make_dspin(0, 100, 14.0)
        self.sp_pkp = make_dspin(0, 200, 50.0)
        self.sp_pkd = make_dspin(0, 100, 10.0)
        self.cmb_tmode.currentTextChanged.connect(self._sync_yaw_pd_knobs)
        self.btn_apply_vis = make_btn(
            "下发视觉参数",
            lambda: actions.on_apply_vision_pd(
                self.cmb_tmode.currentText(), self.sp_ykp.value(), self.sp_ykd.value(), self.sp_pkp.value(), self.sp_pkd.value()
            ),
            "btnPrimary",
        )
        self.btn_rst_tr = make_btn("复位跟踪器", actions.on_reset_tracker)
        gv.addWidget(QtWidgets.QLabel("追踪模式 TrackMode"), 0, 0)
        gv.addWidget(self.cmb_tmode, 0, 1, 1, 2)
        gv.addWidget(QtWidgets.QLabel("Yaw Kp / Kd"), 1, 0)
        gv.addWidget(self.sp_ykp, 1, 1)
        gv.addWidget(self.sp_ykd, 1, 2)
        gv.addWidget(QtWidgets.QLabel("Pitch Kp / Kd"), 2, 0)
        gv.addWidget(self.sp_pkp, 2, 1)
        gv.addWidget(self.sp_pkd, 2, 2)
        vbtn = QtWidgets.QHBoxLayout()
        vbtn.addWidget(self.btn_apply_vis)
        vbtn.addWidget(self.btn_rst_tr)
        vbtn.addStretch(1)
        gv.addLayout(vbtn, 3, 0, 1, 3)
        vlay.addWidget(grp_v)
        vlay.addStretch(1)
        self.stack.addWidget(pg_vis)
        self._sync_yaw_pd_knobs()

    def _sync_yaw_pd_knobs(self, _text: str = "") -> None:
        chassis = self.cmb_tmode.currentText() == "chassis"
        tip = "chassis 转向不使用云台 Yaw PD" if chassis else ""
        for w in (self.sp_ykp, self.sp_ykd):
            w.setEnabled(not chassis)
            w.setToolTip(tip)


class LogTabWidget(QtWidgets.QWidget):
    """Tab 4：协议与系统日志面板。"""

    def __init__(self, actions: CockpitActions, parent=None) -> None:
        super().__init__(parent)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(6)
        bar = QtWidgets.QHBoxLayout()
        self.cmb_log = QtWidgets.QComboBox()
        self.cmb_log.addItems(LOG_TAGS)
        self.chk_autoscroll = make_chk("自动滚动", checked=True)
        btn_clr = make_btn("清空日志", lambda: (actions.on_clear_logs(), self.txt_log.clear()))
        bar.addWidget(QtWidgets.QLabel("过滤"))
        bar.addWidget(self.cmb_log)
        bar.addWidget(self.chk_autoscroll)
        bar.addStretch(1)
        bar.addWidget(btn_clr)
        lay.addLayout(bar)
        self.txt_log = QtWidgets.QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setStyleSheet("font-family: monospace; font-size: 12px;")
        lay.addWidget(self.txt_log, 1)
