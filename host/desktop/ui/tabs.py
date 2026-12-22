"""host/desktop/ui/tabs.py — 左侧自适应主视口与右侧四大功能 Tab 构建混入。"""

from __future__ import annotations

from typing import Dict

from ui.qt_compat import NoFocus, QtWidgets, Vertical
from ui.styles import CAP_BADGES, CAP_BADGE_OFF, LOG_TAGS, MODE_LABELS, SONAR_STOP_MM
from ui.widgets import ChassisCanvas, JoystickPad, ScopeCanvas, VisionCanvas


class TabsBuilderMixin:
    """由 QtGroundStationWindow 混入，拆分左栏主视口与右侧四 Tab（驾驶与云台/示波器/调参与标定/日志）的控件构建。"""

    @staticmethod
    def _make_page(margins=(10, 8, 10, 8), spacing: int = 6):
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(*margins)
        lay.setSpacing(spacing)
        return page, lay

    @staticmethod
    def _make_dspin(lo: float, hi: float, val: float) -> QtWidgets.QDoubleSpinBox:
        sp = QtWidgets.QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setValue(val)
        sp.setMinimumWidth(78)
        return sp

    @staticmethod
    def _add_slider_row(grid: QtWidgets.QGridLayout, row: int, label: str, sl, sp) -> None:
        grid.addWidget(QtWidgets.QLabel(label), row, 0)
        grid.addWidget(sl, row, 1)
        grid.addWidget(sp, row, 2)

    # ------------------------------------------------------------------ 左栏：自适应主视口 + 3x2 遥测卡
    def _build_left_stage(self) -> QtWidgets.QWidget:
        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(6)

        # 顶栏：视图切换 + 一键收起
        bar = QtWidgets.QHBoxLayout()
        bar.setSpacing(6)
        self.btn_view_fpv = QtWidgets.QPushButton("FPV 图传")
        self.btn_view_chassis = QtWidgets.QPushButton("底盘态势")
        self.btn_view_split = QtWidgets.QPushButton("上下分屏")
        self._left_view_btns = {
            "fpv": self.btn_view_fpv,
            "chassis": self.btn_view_chassis,
            "split": self.btn_view_split,
        }
        grp_v = QtWidgets.QButtonGroup(left)
        grp_v.setExclusive(True)
        for key, btn in self._left_view_btns.items():
            btn.setCheckable(True)
            btn.setFocusPolicy(NoFocus)
            grp_v.addButton(btn)
            btn.clicked.connect(lambda _=False, k=key: self._set_left_view(k))
            bar.addWidget(btn)
        self.btn_view_chassis.setChecked(True)
        bar.addStretch(1)
        self.btn_collapse_left = self._make_btn(
            "◀ 收起", lambda: self._set_left_collapsed(True),
            tip="折叠左栏，让右侧示波器/调参/日志获得全宽视图", no_focus=True,
        )
        bar.addWidget(self.btn_collapse_left)
        lv.addLayout(bar)

        # 主视口：单实例 VisionCanvas + ChassisCanvas，借 QSplitter(Vertical) 实现单视口/上下分屏零拷贝切换
        self.viewport_split = QtWidgets.QSplitter(Vertical)
        self.vision_canvas = VisionCanvas()
        self.chassis = ChassisCanvas()
        self.viewport_split.addWidget(self.vision_canvas)
        self.viewport_split.addWidget(self.chassis)
        self.vision_canvas.setVisible(False)
        lv.addWidget(self.viewport_split, 1)

        # 停靠视觉三态条（仅 UDP 有视觉插件时显示，串口/纯中继彻底隐藏）
        self.vision_bar = QtWidgets.QWidget()
        vb = QtWidgets.QHBoxLayout(self.vision_bar)
        vb.setContentsMargins(0, 0, 0, 0)
        vb.setSpacing(6)
        self._vision_mode_btns: Dict[str, QtWidgets.QPushButton] = {}
        for mode_key, label in (
            ("stream", "STREAM 纯图传"),
            ("detect", "DETECT 仅检测"),
            ("track", "TRACK 追踪"),
        ):
            btn = QtWidgets.QPushButton(label)
            btn.setFocusPolicy(NoFocus)
            btn.clicked.connect(lambda _=False, m=mode_key: self._safe(lambda: self.gs.set_agent_vision(vision_mode=m)))
            self._vision_mode_btns[mode_key] = btn
            vb.addWidget(btn, 1)
        self.btn_rst_tr = self._make_btn(
            "复位跟踪", lambda: self._safe(self.gs.reset_agent_tracker),
            tip="复位树莓派视觉跟踪器（云台回 90°）", no_focus=True,
        )
        vb.addWidget(self.btn_rst_tr)
        self.vision_bar.setVisible(False)
        lv.addWidget(self.vision_bar)

        # 3x2 等宽遥测数值卡
        cards = QtWidgets.QGridLayout()
        cards.setSpacing(6)
        self.card: Dict[str, QtWidgets.QLabel] = {}
        for i, (key, label) in enumerate((
            ("dist", "超声距离"),
            ("yaw", "IMU 偏航"),
            ("spd", "轮速 L/R (cps)"),
            ("line", "循迹 / 误差"),
            ("cmd", "油门/转向 · PWM"),
            ("ir", "红外 · 速度档"),
        )):
            box, val = self._make_metric_card(label)
            cards.addWidget(box, i // 3, i % 3)
            self.card[key] = val
        lv.addLayout(cards)
        return left

    # ------------------------------------------------------------------ Tab 1：驾驶与云台（含外层 QScrollArea 兜底）
    def _build_tab_drive(self) -> QtWidgets.QWidget:
        page, lay = self._make_page((10, 8, 10, 8), spacing=6)

        grp_m = QtWidgets.QGroupBox("固件模式（System.SetMode 0x10，PS2 切换实时高亮）")
        vm = QtWidgets.QVBoxLayout(grp_m)
        vm.setContentsMargins(6, 4, 6, 4)
        vm.setSpacing(5)
        hm = QtWidgets.QHBoxLayout()
        hm.setSpacing(6)
        self._mode_btns: Dict[int, QtWidgets.QPushButton] = {}
        for mid, label in MODE_LABELS.items():
            b = QtWidgets.QPushButton(label)
            b.setMinimumHeight(30)
            b.setFocusPolicy(NoFocus)
            if mid == 3:
                b.clicked.connect(lambda _=False: self._safe(self.gs.enter_link_and_arm))
            else:
                b.clicked.connect(lambda _=False, m=mid: self._safe(lambda m=m: self.gs.set_mode(m)))
            hm.addWidget(b)
            self._mode_btns[mid] = b
        vm.addLayout(hm)

        # 固件能力紧凑条（7B GetStatus 到达后展示 8 枚微徽章，老固件降级提示全开放）
        cap_row = QtWidgets.QHBoxLayout()
        cap_row.setSpacing(4)
        lbl_cap_hdr = QtWidgets.QLabel("固件能力:")
        lbl_cap_hdr.setStyleSheet("color: #94a3b8; font-size: 11px; background: transparent;")
        cap_row.addWidget(lbl_cap_hdr)
        self.lbl_caps_unknown = QtWidgets.QLabel("未上报（兼容模式：控件全开放）")
        self.lbl_caps_unknown.setStyleSheet("color: #94a3b8; font-size: 11px; background: transparent;")
        cap_row.addWidget(self.lbl_caps_unknown)
        self._cap_badges: Dict[str, QtWidgets.QLabel] = {}
        for key, _bit, label in CAP_BADGES:
            bdg = QtWidgets.QLabel(label)
            bdg.setStyleSheet(CAP_BADGE_OFF)
            bdg.setVisible(False)
            cap_row.addWidget(bdg)
            self._cap_badges[key] = bdg
        cap_row.addStretch(1)
        vm.addLayout(cap_row)
        lay.addWidget(grp_m)

        # 底盘驾驶区
        self.grp_drive = QtWidgets.QGroupBox("底盘驾驶（Offboard + Armed 生效）")
        vd = QtWidgets.QVBoxLayout(self.grp_drive)
        vd.setContentsMargins(8, 6, 8, 6)
        vd.setSpacing(6)

        # OwnerVision 内联锁态提示条（放在 drive_controls 外部，确保「切回 PC 接管」始终可点击）
        self.lock_drive_bar = QtWidgets.QFrame()
        self.lock_drive_bar.setObjectName("lockBar")
        hl = QtWidgets.QHBoxLayout(self.lock_drive_bar)
        hl.setContentsMargins(8, 5, 8, 5)
        hl.setSpacing(8)
        lbl_lock = QtWidgets.QLabel("VISION 追踪接管中 — PC 底盘与二维云台直控已锁定")
        lbl_lock.setStyleSheet("color: #93c5fd; font-weight: 600; background: transparent;")
        lbl_lock.setWordWrap(True)
        btn_takeover_inline = self._make_btn(
            "一键切回 PC 接管", self._on_takeover_pc, "btnTeal",
            "发送 set_owner(pc)，退出 TRACK 并将控制权交回 PC", no_focus=True,
        )
        hl.addWidget(lbl_lock, 1)
        hl.addWidget(btn_takeover_inline)
        self.lock_drive_bar.setVisible(False)
        vd.addWidget(self.lock_drive_bar)

        self.drive_controls = QtWidgets.QWidget()
        vdc = QtWidgets.QVBoxLayout(self.drive_controls)
        vdc.setContentsMargins(0, 0, 0, 0)
        vdc.setSpacing(6)

        sw = QtWidgets.QHBoxLayout()
        sw.setSpacing(6)
        self.btn_page_drive = QtWidgets.QPushButton("Drive 摇杆 (0x01)")
        self.btn_page_wheel = QtWidgets.QPushButton("Wheel 双轮 (0x02)")
        for b in (self.btn_page_drive, self.btn_page_wheel):
            b.setCheckable(True)
            b.setFocusPolicy(NoFocus)
            sw.addWidget(b, 1)
        self.btn_page_drive.setChecked(True)
        grp_pg = QtWidgets.QButtonGroup(self.drive_controls)
        grp_pg.setExclusive(True)
        grp_pg.addButton(self.btn_page_drive)
        grp_pg.addButton(self.btn_page_wheel)
        self.btn_page_drive.clicked.connect(lambda: self._set_drive_page(0))
        self.btn_page_wheel.clicked.connect(lambda: self._set_drive_page(1))
        self.btn_steer_ak = self._make_btn(
            "AK 阿克曼", lambda: self._safe(lambda: self.gs.set_steer_strategy(True)),
            tip="切换底盘转向策略为阿克曼（CMD_CHASSIS_SET_STEER 0x09，需 CAP_STEER_SERVO + 静止）", no_focus=True,
        )
        self.btn_steer_ar = self._make_btn(
            "AR 差速", lambda: self._safe(lambda: self.gs.set_steer_strategy(False)),
            tip="切换底盘转向策略为差速（CMD_CHASSIS_SET_STEER 0x09，需 CAP_STEER_SERVO + 静止）", no_focus=True,
        )
        sw.addWidget(self.btn_steer_ak)
        sw.addWidget(self.btn_steer_ar)
        vdc.addLayout(sw)

        self.stack_drive = QtWidgets.QStackedWidget()
        vdc.addWidget(self.stack_drive, 1)

        # -- Drive 页
        pg_drive = QtWidgets.QWidget()
        hd = QtWidgets.QHBoxLayout(pg_drive)
        hd.setContentsMargins(0, 2, 0, 0)
        hd.setSpacing(8)
        self.pad = JoystickPad()
        self.pad.on_change = self._on_pad_change
        hd.addWidget(self.pad, 2)

        side = QtWidgets.QGridLayout()
        side.setVerticalSpacing(6)
        side.setHorizontalSpacing(6)
        self.chk_hold = QtWidgets.QCheckBox("Hold 锁定")
        self.chk_hold.setToolTip("松手不自动回中")
        self.chk_hold.toggled.connect(self._on_hold_toggled)
        self.chk_kb = QtWidgets.QCheckBox("WASD / 方向键")
        self.chk_kb.setToolTip("任意右侧 Tab 均生效（输入框聚焦时自动屏蔽，Esc 退回主窗口）")
        self.chk_kb.setChecked(True)
        self.chk_kb.toggled.connect(lambda _on: self._clear_keys())
        self.sp_scale = self._make_spin(10, 100, 60, 68)
        self.sp_scale.setSuffix(" %")
        self.sp_scale.setToolTip("摇杆满偏对应的最大油门/转向百分比（安全限幅）")
        self.sp_kb = self._make_spin(10, 100, 40, 68)
        self.sp_kb.setSuffix(" %")
        self.sl_lvl, self.sp_lvl = self._make_slider_pair(
            0, 90, self.gs.level, lambda v: self._queue("level", lambda: self.gs.set_level(v)), spin_width=64,
        )
        self.lbl_out = QtWidgets.QLabel("下发：T:+0 / S:+0")
        self.lbl_out.setStyleSheet("font-family: monospace; font-size: 13px; color: #fbbf24;")
        btn_zero = QtWidgets.QPushButton("归零")
        btn_zero.setFocusPolicy(NoFocus)
        btn_zero.clicked.connect(lambda: self.pad.recenter(notify=True))

        chk_row = QtWidgets.QHBoxLayout()
        chk_row.addWidget(self.chk_hold)
        chk_row.addWidget(self.chk_kb)
        chk_row.addStretch(1)
        side.addLayout(chk_row, 0, 0, 1, 3)

        side.addWidget(QtWidgets.QLabel("摇杆限幅"), 1, 0)
        side.addWidget(self.sp_scale, 1, 1, 1, 2)
        side.addWidget(QtWidgets.QLabel("键盘力度"), 2, 0)
        side.addWidget(self.sp_kb, 2, 1, 1, 2)
        self._add_slider_row(side, 3, "速度档 Level", self.sl_lvl, self.sp_lvl)
        side.addWidget(self.lbl_out, 4, 0, 1, 2)
        side.addWidget(btn_zero, 4, 2)
        side.addWidget(self._hint("前推正油门 / 右推正转向；Esc 退出输入框焦点。"), 5, 0, 1, 3)
        side.setRowStretch(6, 1)
        side_w = QtWidgets.QWidget()
        side_w.setLayout(side)
        hd.addWidget(side_w, 3)
        self.stack_drive.addWidget(pg_drive)

        # -- Wheel 页
        pg_wheel = QtWidgets.QWidget()
        gw = QtWidgets.QGridLayout(pg_wheel)
        gw.setContentsMargins(0, 6, 0, 0)
        gw.setVerticalSpacing(10)
        self.sl_wl, self.sp_wl = self._make_slider_pair(-100, 100, 0, lambda _v: self._queue_wheel())
        self.sl_wr, self.sp_wr = self._make_slider_pair(-100, 100, 0, lambda _v: self._queue_wheel())
        self.chk_wlink = QtWidgets.QCheckBox("左右联动（同值）")
        self.chk_wlink.toggled.connect(lambda on: on and self.sp_wr.setValue(self.sp_wl.value()))
        self.sp_wl.valueChanged.connect(lambda v: self.chk_wlink.isChecked() and self.sp_wr.setValue(v))
        btn_wzero = QtWidgets.QPushButton("两轮归零")
        btn_wzero.setFocusPolicy(NoFocus)
        btn_wzero.clicked.connect(self._zero_wheels)
        self._add_slider_row(gw, 0, "左轮 L (%)", self.sl_wl, self.sp_wl)
        self._add_slider_row(gw, 1, "右轮 R (%)", self.sl_wr, self.sp_wr)
        gw.addWidget(self.chk_wlink, 2, 1)
        gw.addWidget(btn_wzero, 2, 2)
        gw.addWidget(self._hint(
            "台架标定：架空车轮，逐个给 +30% 核对转向与轮速符号；速度闭环开启时为目标速度百分比。"), 3, 0, 1, 3)
        gw.setRowStretch(4, 1)
        self.stack_drive.addWidget(pg_wheel)
        vd.addWidget(self.drive_controls)
        lay.addWidget(self.grp_drive)

        # 舵机与二维云台（PCA9685 ch0~ch3）
        self.grp_actuators = QtWidgets.QGroupBox("舵机与二维云台（PCA9685 ch0~ch3 · PERM_TUNE）")
        va = QtWidgets.QVBoxLayout(self.grp_actuators)
        va.setContentsMargins(8, 6, 8, 6)
        va.setSpacing(6)

        # ch2/ch3 二维视觉云台子容器（OwnerVision 时整组锁定）
        self.gimbal_controls = QtWidgets.QWidget()
        gg = QtWidgets.QGridLayout(self.gimbal_controls)
        gg.setContentsMargins(0, 0, 0, 0)
        gg.setVerticalSpacing(5)
        gg.setHorizontalSpacing(6)
        def _queue_gm(_v=0) -> None:
            p, y = self.sp_gm_p.value(), self.sp_gm_y.value()
            self._queue("gimbal", lambda p=p, y=y: self.gs.set_gimbal_angle(p, y))

        self.sl_gm_y, self.sp_gm_y = self._make_slider_pair(0, 180, 90, _queue_gm, spin_width=68)
        self.sl_gm_p, self.sp_gm_p = self._make_slider_pair(0, 180, 90, _queue_gm, spin_width=68)
        btn_gm_mid = self._make_btn("双轴回中 90°", self._on_gimbal_center, no_focus=True)
        self.lbl_gm_live = self._hint("Y:--° P:--°")
        self.lbl_gm_live.setStyleSheet("color: #94a3b8; font-family: monospace; font-size: 12px;")
        self._add_slider_row(gg, 0, "视觉云台 Yaw (ch2)", self.sl_gm_y, self.sp_gm_y)
        gg.addWidget(btn_gm_mid, 0, 3)
        self._add_slider_row(gg, 1, "视觉云台 Pitch (ch3)", self.sl_gm_p, self.sp_gm_p)
        gg.addWidget(self.lbl_gm_live, 1, 3)
        va.addWidget(self.gimbal_controls)

        # ch0 转向子容器（无 CAP_STEER_SERVO 时整组置灰防呆）
        self.steer_controls = QtWidgets.QWidget()
        g_str = QtWidgets.QGridLayout(self.steer_controls)
        g_str.setContentsMargins(0, 0, 0, 0)
        g_str.setVerticalSpacing(5)
        g_str.setHorizontalSpacing(6)
        self.sl_str, self.sp_str = self._make_slider_pair(
            0, 180, self.gs.steer_angle, lambda v: self._queue("steer", lambda: self.gs.set_steering_angle(v)), spin_width=68,
        )
        self.sp_pulse = self._make_spin(500, 2500, self.gs.steer_pulse, 82)
        self.sp_pulse.setSuffix(" µs")
        self.sp_pulse.setSingleStep(10)
        def _send_pulse() -> None:
            us = self.sp_pulse.value()
            self._safe(lambda us=us: self.gs.set_steering_pulse(us))

        btn_pulse = self._make_btn("下发脉宽 (0x02)", _send_pulse, no_focus=True)
        btn_center = self._make_btn("回中 (0x03)", self._on_center_steering, no_focus=True)
        self._add_slider_row(g_str, 0, "转向舵机 (ch0·Akeman)", self.sl_str, self.sp_str)
        pulse_row = QtWidgets.QHBoxLayout()
        pulse_row.setSpacing(6)
        for w in (self.sp_pulse, btn_pulse, btn_center):
            pulse_row.addWidget(w)
        pulse_row.addStretch(1)
        g_str.addWidget(QtWidgets.QLabel("转向脉宽微调"), 1, 0)
        g_str.addLayout(pulse_row, 1, 1, 1, 2)
        va.addWidget(self.steer_controls)

        # ch1 声呐扫描子容器（无 CAP_SONAR_SERVO 时整组置灰防呆）
        self.sonar_controls = QtWidgets.QWidget()
        g_son = QtWidgets.QGridLayout(self.sonar_controls)
        g_son.setContentsMargins(0, 0, 0, 0)
        g_son.setVerticalSpacing(5)
        g_son.setHorizontalSpacing(6)
        self.sl_son, self.sp_son = self._make_slider_pair(
            0, 180, self.gs.sonar_angle, lambda v: self._queue("sonar", lambda: self.gs.set_sonar_angle(v)), spin_width=68,
        )
        self._add_slider_row(g_son, 0, "声呐扫描 (ch1)", self.sl_son, self.sp_son)
        preset = QtWidgets.QHBoxLayout()
        preset.setSpacing(4)
        for ang in (0, 45, 90, 135, 180):
            b = QtWidgets.QPushButton(f"{ang}°")
            b.setFixedWidth(48)
            b.setFocusPolicy(NoFocus)
            b.clicked.connect(lambda _=False, a=ang: self.sp_son.setValue(a))
            preset.addWidget(b)
        preset.addStretch(1)
        g_son.addWidget(QtWidgets.QLabel("声呐预设"), 1, 0)
        g_son.addLayout(preset, 1, 1, 1, 2)
        va.addWidget(self.sonar_controls)
        va.addWidget(self._hint(
            "双车架构（akeman / arcade）：ch0 转向仅 Akeman 生效（Arcade 自动置灰）；ch1 声呐扫描与 ch2/ch3 二维视觉云台两车通用。"))
        lay.addWidget(self.grp_actuators)

        # 底部快捷操作条（唯一 chk_cl / chk_tel）
        act = QtWidgets.QHBoxLayout()
        act.setSpacing(8)
        self.chk_cl = QtWidgets.QCheckBox("速度闭环 (0x06)")
        self.chk_cl.setChecked(self.gs.closed_loop)
        self.chk_cl.toggled.connect(lambda on: self._safe(lambda: self.gs.set_closed_loop(on)))
        self.chk_tel = QtWidgets.QCheckBox("10Hz 遥测 (0x12)")
        self.chk_tel.setChecked(self.gs.telemetry_enabled)
        self.chk_tel.toggled.connect(lambda on: self._safe(lambda: self.gs.set_telemetry(on)))
        self.btn_yaw = self._make_btn("IMU 偏航清零", lambda: self._safe(self.gs.reset_yaw), no_focus=True)
        self.btn_ping = self._make_btn("Ping + 同步", lambda: self._safe(lambda: (self.gs.ping(), self.gs.request_status())), no_focus=True)
        for w in (self.chk_cl, self.chk_tel):
            act.addWidget(w)
        act.addStretch(1)
        for w in (self.btn_yaw, self.btn_ping):
            act.addWidget(w)
        lay.addLayout(act)
        lay.addStretch(1)

        page.setObjectName("scrollContent")
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(page)
        return scroll

    def _on_gimbal_center(self) -> None:
        self._pending.pop("gimbal", None)
        for w in (self.sp_gm_p, self.sl_gm_p, self.sp_gm_y, self.sl_gm_y):
            self._set_silent(w, 90)
        self._safe(lambda: self.gs.set_gimbal_angle(90, 90))

    # ------------------------------------------------------------------ Tab 2：实时示波器
    def _build_tab_scope(self) -> QtWidgets.QWidget:
        page, lay = self._make_page((10, 10, 10, 10))
        self.sc_spd = ScopeCanvas("轮速 Wheel Speed (counts/s)", -500, 500, ref_y=0.0)
        self.sc_dst = ScopeCanvas(f"超声距离 (mm)  [红虚线 = {SONAR_STOP_MM}mm 停车阈值]", 0, 2000, ref_y=float(SONAR_STOP_MM))
        self.sc_yaw = ScopeCanvas("IMU 偏航 Yaw (deg)", -35, 35, ref_y=0.0)
        for sc in (self.sc_spd, self.sc_dst, self.sc_yaw):
            lay.addWidget(sc, 1)
        bar = QtWidgets.QHBoxLayout()
        self.chk_pause = QtWidgets.QCheckBox("暂停波形")
        self.chk_pause.toggled.connect(lambda on: setattr(self, "_scope_paused", bool(on)))
        btn_csv = QtWidgets.QPushButton("导出 60s 遥测 CSV")
        btn_csv.clicked.connect(self._on_export_csv)
        bar.addWidget(self.chk_pause)
        bar.addStretch(1)
        bar.addWidget(self._hint("显示最近 18s（180 点 @10Hz）；CSV 导出完整 60s 缓存。"))
        bar.addWidget(btn_csv)
        lay.addLayout(bar)
        return page

    # ------------------------------------------------------------------ Tab 3：调参与标定（固件 PID + 视觉追踪 PD）
    def _build_tab_tune(self) -> QtWidgets.QWidget:
        page, lay = self._make_page((10, 8, 10, 8), spacing=6)

        sw = QtWidgets.QHBoxLayout()
        sw.setSpacing(6)
        self.btn_tune_fw = QtWidgets.QPushButton("固件 PID 与 Auto-Tune")
        self.btn_tune_vis = QtWidgets.QPushButton("视觉追踪 PD (UDP)")
        grp_t = QtWidgets.QButtonGroup(page)
        grp_t.setExclusive(True)
        for idx, b in enumerate((self.btn_tune_fw, self.btn_tune_vis)):
            b.setCheckable(True)
            b.setFocusPolicy(NoFocus)
            grp_t.addButton(b)
            b.clicked.connect(lambda _=False, i=idx: self._set_tune_subpage(i))
            sw.addWidget(b, 1)
        self.btn_tune_fw.setChecked(True)
        lay.addLayout(sw)

        self.stack_tune = QtWidgets.QStackedWidget()
        lay.addWidget(self.stack_tune, 1)

        # ---- 子页 A：固件 PID 与 Auto-Tune
        pg_fw, flay = self._make_page((0, 2, 0, 0), spacing=6)
        grp = QtWidgets.QGroupBox("三套固件 PID（整数定点，RAM 生效，断电恢复 config.go 默认值）")
        self.lbl_tune_mirror = self._hint("PID / MaxPulses / Heading 为上位机本机镜像（未从车端回读）")
        flay.addWidget(self.lbl_tune_mirror)
        pg = QtWidgets.QGridLayout(grp)
        pg.setVerticalSpacing(8)
        for c, t in enumerate(("控制环", "Kp", "Ki", "Kd / 死区(0.01°)", "")):
            lb = QtWidgets.QLabel(t)
            lb.setStyleSheet("color: #94a3b8;")
            pg.addWidget(lb, 0, c)
        pid_specs = (
            ("Auto 航向保持 PI", self.gs.heading_pi, (5000, 5000, 2000),
             ("sp_hkp", "sp_hki", "sp_hdb"), "btn_pid_heading", "下发航向 PI (0x08)", "btnTeal", self.gs.set_heading_pi),
            ("5 路循迹 Line PID", self.gs.line_pid, (10000, 10000, 10000),
             ("sp_lkp", "sp_lki", "sp_lkd"), "btn_pid_line", "下发循迹 PID (0x03)", "btnPrimary", self.gs.set_line_pid),
            ("编码器速度 Speed PID", self.gs.speed_pid, (10000, 10000, 10000),
             ("sp_skp", "sp_ski", "sp_skd"), "btn_pid_speed", "下发速度 PID (0x05)", "btnPrimary", self.gs.set_speed_pid),
        )
        for r, (name, init, lims, attrs, btn_attr, btn_txt, obj_name, setter) in enumerate(pid_specs, start=1):
            spins = tuple(self._make_spin(0, hi, v, 76) for hi, v in zip(lims, init))
            for attr, sp in zip(attrs, spins):
                setattr(self, attr, sp)
            btn = QtWidgets.QPushButton(btn_txt)
            btn.setObjectName(obj_name)
            def _send_pid(_=False, fn=setter, ss=spins) -> None:
                vals = tuple(s.value() for s in ss)
                self._safe(lambda fn=fn, vals=vals: fn(*vals))

            btn.clicked.connect(_send_pid)
            setattr(self, btn_attr, btn)
            pg.addWidget(QtWidgets.QLabel(name), r, 0)
            for c, w in enumerate((*spins, btn), start=1):
                pg.addWidget(w, r, c)
        flay.addWidget(grp)

        self.grp_enc = QtWidgets.QGroupBox("编码器量程标定（SetMaxPulses 0x07：100% PWM 时每 50ms 脉冲数）")
        he = QtWidgets.QHBoxLayout(self.grp_enc)
        self.sp_mpl = self._make_spin(1, 65535, self.gs.max_pulses[0], 84)
        self.sp_mpr = self._make_spin(1, 65535, self.gs.max_pulses[1], 84)
        btn_mp = QtWidgets.QPushButton("下发 MaxPulses")
        btn_mp.setObjectName("btnPrimary")
        def _send_mp() -> None:
            l, r = self.sp_mpl.value(), self.sp_mpr.value()
            self._safe(lambda l=l, r=r: self.gs.set_max_pulses(l, r))

        btn_mp.clicked.connect(_send_mp)
        for w in (QtWidgets.QLabel("左 L"), self.sp_mpl, QtWidgets.QLabel("右 R"), self.sp_mpr, btn_mp):
            he.addWidget(w)
        he.addStretch(1)
        flay.addWidget(self.grp_enc)

        grp_at = QtWidgets.QGroupBox("速度环一键自动整定（FOPDT 辨识 + IMC 初值 + 闭环坐标下降）")
        vat = QtWidgets.QVBoxLayout(grp_at)
        bar = QtWidgets.QHBoxLayout()
        self.btn_at = QtWidgets.QPushButton("一键 Auto-Tune")
        self.btn_at.setObjectName("btnTeal")
        self.btn_at.clicked.connect(lambda: self._safe(self.gs.start_autotune))
        self.btn_ap_at = QtWidgets.QPushButton("应用最优 PID + MaxPulses")
        self.btn_ap_at.clicked.connect(self._on_apply_autotune)
        btn_go = QtWidgets.QPushButton("导出 config.go 片段")
        btn_go.clicked.connect(self._on_export_go)
        for w in (self.btn_at, self.btn_ap_at, btn_go):
            bar.addWidget(w)
        bar.addStretch(1)
        vat.addLayout(bar)
        self.lbl_tune = QtWidgets.QLabel("就绪")
        self.lbl_tune.setStyleSheet("color: #34d399; font-family: monospace;")
        self.lbl_tune.setWordWrap(True)
        vat.addWidget(self.lbl_tune)
        vat.addWidget(self._hint("实机整定会临时独占串口并自动重连；请把车轮架空。未连接时使用仿真电机模型。"))
        self.sc_tune = ScopeCanvas("Auto-Tune 闭环阶跃响应", 0, 200)
        vat.addWidget(self.sc_tune, 1)
        flay.addWidget(grp_at, 1)
        self.stack_tune.addWidget(pg_fw)

        # ---- 子页 B：视觉追踪 PD (UDP)
        pg_vis, vlay = self._make_page((0, 2, 0, 0), spacing=8)
        self.lbl_agent = self._banner()
        self.lbl_agent.setText("未通过 udp:// 连接树莓派 car-agent")
        vlay.addWidget(self.lbl_agent)

        grp_v = QtWidgets.QGroupBox("树莓派视觉追踪 PD 参数（仅 udp:// 连 car-agent 且加载模型时生效）")
        gv = QtWidgets.QGridLayout(grp_v)
        gv.setVerticalSpacing(8)
        gv.setHorizontalSpacing(8)

        self.cmb_tmode = QtWidgets.QComboBox()
        self.cmb_tmode.addItems(["gimbal", "cascade", "chassis"])
        self.sp_ykp = self._make_dspin(0, 200, 65.0)
        self.sp_ykd = self._make_dspin(0, 100, 14.0)
        self.cmb_tmode.currentTextChanged.connect(self._sync_yaw_pd_knobs)
        self.sp_pkp = self._make_dspin(0, 200, 50.0)
        self.sp_pkd = self._make_dspin(0, 100, 10.0)
        self.btn_apply_vis = QtWidgets.QPushButton("下发视觉参数")
        self.btn_apply_vis.setObjectName("btnPrimary")
        def _send_vis() -> None:
            tm = self.cmb_tmode.currentText()
            ykp, ykd = self.sp_ykp.value(), self.sp_ykd.value()
            pkp, pkd = self.sp_pkp.value(), self.sp_pkd.value()
            self._safe(
                lambda tm=tm, ykp=ykp, ykd=ykd, pkp=pkp, pkd=pkd: self.gs.set_agent_vision(
                    track_mode=tm,
                    yaw_kp=ykp,
                    yaw_kd=ykd,
                    pitch_kp=pkp,
                    pitch_kd=pkd,
                )
            )

        self.btn_apply_vis.clicked.connect(_send_vis)
        self.btn_rst_tr_tune = QtWidgets.QPushButton("复位跟踪器 (回90°)")
        self.btn_rst_tr_tune.clicked.connect(lambda: self._safe(self.gs.reset_agent_tracker))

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
        vbtn.addWidget(self.btn_rst_tr_tune)
        vbtn.addStretch(1)
        gv.addLayout(vbtn, 3, 0, 1, 3)
        gv.addWidget(self._hint(
            "可与左侧 FPV 画面并排在线调参：需点击「下发视觉参数」才会发送至 car-agent；"
            "三态形态切换（STREAM/DETECT/TRACK）位于左侧视口下方。"), 4, 0, 1, 3)
        vlay.addWidget(grp_v)
        vlay.addStretch(1)
        self.stack_tune.addWidget(pg_vis)
        self._sync_yaw_pd_knobs()
        return page

    def _sync_yaw_pd_knobs(self, _text: str = "") -> None:
        chassis = self.cmb_tmode.currentText() == "chassis"
        tip = (
            "chassis 转向使用 TurnGain/TurnKd，当前旋钮仅在 gimbal/cascade 下生效"
            if chassis else ""
        )
        for w in (self.sp_ykp, self.sp_ykd):
            w.setEnabled(not chassis)
            w.setToolTip(tip)

    # ------------------------------------------------------------------ Tab 4：协议日志
    def _build_tab_log(self) -> QtWidgets.QWidget:
        page, lay = self._make_page((10, 10, 10, 10))
        bar = QtWidgets.QHBoxLayout()
        self.cmb_log = QtWidgets.QComboBox()
        self.cmb_log.addItems(LOG_TAGS)
        self.chk_autoscroll = QtWidgets.QCheckBox("自动滚动")
        self.chk_autoscroll.setChecked(True)
        btn_clr = QtWidgets.QPushButton("清空日志")
        btn_clr.clicked.connect(lambda: (self.gs.clear_logs(), self.txt_log.clear()))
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
        return page
