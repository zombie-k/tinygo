"""host/desktop/ui/tabs.py — 右侧五大功能 Tab 构建混入（驾驶/视觉/示波器/PID/日志）。"""

from __future__ import annotations

from typing import Dict

from ui.qt_compat import Horizontal, NoFocus, QtWidgets
from ui.styles import LOG_TAGS, MODE_LABELS, SONAR_STOP_MM
from ui.widgets import JoystickPad, ScopeCanvas, VisionCanvas


class TabsBuilderMixin:
    """由 QtGroundStationWindow 混入，拆分右侧五大 Tab 页面（驾驶/视觉/示波器/PID/日志）的控件构建。"""

    def _build_tab_drive(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(8)

        self.banner_drive = self._banner()
        lay.addWidget(self.banner_drive)

        grp_m = QtWidgets.QGroupBox("运行模式（System.SetMode 0x10，PS2 切换也会实时高亮）")
        hm = QtWidgets.QHBoxLayout(grp_m)
        self._mode_btns: Dict[int, QtWidgets.QPushButton] = {}
        for mid, label in MODE_LABELS.items():
            b = QtWidgets.QPushButton(label)
            b.setMinimumHeight(34)
            b.clicked.connect(lambda _=False, m=mid: self._safe(lambda: self.gs.set_mode(m)))
            hm.addWidget(b)
            self._mode_btns[mid] = b
        lay.addWidget(grp_m)

        # 驾驶区：Drive / Wheel 切换
        grp_d = QtWidgets.QGroupBox("UART 驾驶（仅 Offboard+Armed 生效）")
        vd = QtWidgets.QVBoxLayout(grp_d)
        sw = QtWidgets.QHBoxLayout()
        self.btn_page_drive = QtWidgets.QPushButton("Drive 油门/转向 (0x01)")
        self.btn_page_wheel = QtWidgets.QPushButton("Wheel 左/右轮直控 (0x02)")
        for b in (self.btn_page_drive, self.btn_page_wheel):
            b.setCheckable(True)
            b.setFocusPolicy(NoFocus)
            b.setMinimumWidth(220)
            sw.addWidget(b)
        self.btn_page_drive.setChecked(True)
        grp_pg = QtWidgets.QButtonGroup(grp_d)
        grp_pg.setExclusive(True)
        grp_pg.addButton(self.btn_page_drive)
        grp_pg.addButton(self.btn_page_wheel)
        self.btn_page_drive.clicked.connect(lambda: self._set_drive_page(0))
        self.btn_page_wheel.clicked.connect(lambda: self._set_drive_page(1))
        sw.addStretch(1)
        vd.addLayout(sw)

        self.stack_drive = QtWidgets.QStackedWidget()
        vd.addWidget(self.stack_drive, 1)

        # -- Drive 页
        pg_drive = QtWidgets.QWidget()
        hd = QtWidgets.QHBoxLayout(pg_drive)
        hd.setContentsMargins(0, 4, 0, 0)
        self.pad = JoystickPad()
        self.pad.on_change = self._on_pad_change
        hd.addWidget(self.pad, 3)

        side = QtWidgets.QGridLayout()
        side.setVerticalSpacing(8)
        self.chk_hold = QtWidgets.QCheckBox("Hold 锁定（松手不回中）")
        self.chk_hold.toggled.connect(self._on_hold_toggled)
        self.chk_kb = QtWidgets.QCheckBox("键盘驾驶 WASD / 方向键（按住生效，松开归零）")
        self.chk_kb.setChecked(True)
        self.chk_kb.toggled.connect(lambda _on: self._clear_keys())
        self.sp_scale = self._make_spin(10, 100, 60, 70)
        self.sp_scale.setSuffix(" %")
        self.sp_scale.setToolTip("摇杆满偏对应的最大油门/转向百分比（安全限幅）")
        self.sp_kb = self._make_spin(10, 100, 40, 70)
        self.sp_kb.setSuffix(" %")
        self.lbl_out = QtWidgets.QLabel("下发：油门 +0 / 转向 +0")
        self.lbl_out.setStyleSheet("font-family: monospace; font-size: 14px; color: #fbbf24;")
        btn_zero = QtWidgets.QPushButton("归零")
        btn_zero.clicked.connect(lambda: self.pad.recenter(notify=True))

        side.addWidget(self.chk_hold, 0, 0, 1, 2)
        side.addWidget(self.chk_kb, 1, 0, 1, 2)
        side.addWidget(QtWidgets.QLabel("摇杆限幅"), 2, 0)
        side.addWidget(self.sp_scale, 2, 1)
        side.addWidget(QtWidgets.QLabel("键盘力度"), 3, 0)
        side.addWidget(self.sp_kb, 3, 1)
        side.addWidget(self.lbl_out, 4, 0, 1, 2)
        side.addWidget(btn_zero, 5, 0, 1, 2)
        side.addWidget(self._hint("PS2 / 固件约定：前推为正油门，右推为正转向（ArcadeMix 左轮 = 油门 + 转向）。"), 6, 0, 1, 2)
        side.setRowStretch(7, 1)
        side_w = QtWidgets.QWidget()
        side_w.setLayout(side)
        hd.addWidget(side_w, 2)
        self.stack_drive.addWidget(pg_drive)

        # -- Wheel 页
        pg_wheel = QtWidgets.QWidget()
        gw = QtWidgets.QGridLayout(pg_wheel)
        gw.setContentsMargins(0, 8, 0, 0)
        gw.setVerticalSpacing(12)
        self.sl_wl, self.sp_wl = self._make_slider_pair(-100, 100, 0, lambda _v: self._queue_wheel())
        self.sl_wr, self.sp_wr = self._make_slider_pair(-100, 100, 0, lambda _v: self._queue_wheel())
        self.chk_wlink = QtWidgets.QCheckBox("左右联动（同值）")
        self.chk_wlink.toggled.connect(lambda on: on and self.sp_wr.setValue(self.sp_wl.value()))
        self.sp_wl.valueChanged.connect(lambda v: self.chk_wlink.isChecked() and self.sp_wr.setValue(v))
        btn_wzero = QtWidgets.QPushButton("两轮归零")
        btn_wzero.clicked.connect(self._zero_wheels)
        gw.addWidget(QtWidgets.QLabel("左轮 L (%)"), 0, 0)
        gw.addWidget(self.sl_wl, 0, 1)
        gw.addWidget(self.sp_wl, 0, 2)
        gw.addWidget(QtWidgets.QLabel("右轮 R (%)"), 1, 0)
        gw.addWidget(self.sl_wr, 1, 1)
        gw.addWidget(self.sp_wr, 1, 2)
        gw.addWidget(self.chk_wlink, 2, 1)
        gw.addWidget(btn_wzero, 2, 2)
        gw.addWidget(self._hint(
            "台架标定：架空车轮，逐个给 +30% 观察转向与遥测轮速符号——正指令应得到正 counts/s；"
            "若相反，修改 config.go 的 EncoderSignL/R 或电机极性。速度闭环开启时该值是目标速度百分比。"), 3, 0, 1, 3)
        gw.setRowStretch(4, 1)
        self.stack_drive.addWidget(pg_wheel)
        lay.addWidget(grp_d, 1)

        # 执行器与标定
        grp_s = QtWidgets.QGroupBox("执行器与标定（PERM_TUNE：未武装或 Offboard）")
        gs_ = QtWidgets.QGridLayout(grp_s)
        gs_.setVerticalSpacing(8)
        self.sl_lvl, self.sp_lvl = self._make_slider_pair(
            0, 90, self.gs.level, lambda v: self._queue("level", lambda: self.gs.set_level(v)))
        self.sl_str, self.sp_str = self._make_slider_pair(
            0, 180, self.gs.steer_angle, lambda v: self._queue("steer", lambda: self.gs.set_steering_angle(v)))
        self.sl_son, self.sp_son = self._make_slider_pair(
            0, 180, self.gs.sonar_angle, lambda v: self._queue("sonar", lambda: self.gs.set_sonar_angle(v)))
        self.sp_pulse = self._make_spin(500, 2500, self.gs.steer_pulse, 90)
        self.sp_pulse.setSuffix(" µs")
        self.sp_pulse.setSingleStep(10)
        btn_pulse = QtWidgets.QPushButton("下发脉宽 (0x02)")
        btn_pulse.clicked.connect(lambda: self._safe(lambda: self.gs.set_steering_pulse(self.sp_pulse.value())))
        btn_center = QtWidgets.QPushButton("回中 Center (0x03)")
        btn_center.clicked.connect(self._on_center_steering)

        gs_.addWidget(QtWidgets.QLabel("速度档 Level"), 0, 0)
        gs_.addWidget(self.sl_lvl, 0, 1)
        gs_.addWidget(self.sp_lvl, 0, 2)
        gs_.addWidget(QtWidgets.QLabel("转向/云台舵机角度"), 1, 0)
        gs_.addWidget(self.sl_str, 1, 1)
        gs_.addWidget(self.sp_str, 1, 2)
        pulse_row = QtWidgets.QHBoxLayout()
        pulse_row.addWidget(self.sp_pulse)
        pulse_row.addWidget(btn_pulse)
        pulse_row.addWidget(btn_center)
        pulse_row.addStretch(1)
        gs_.addWidget(QtWidgets.QLabel("舵机脉宽微调"), 2, 0)
        gs_.addLayout(pulse_row, 2, 1, 1, 2)
        gs_.addWidget(QtWidgets.QLabel("声呐云台角度"), 3, 0)
        gs_.addWidget(self.sl_son, 3, 1)
        gs_.addWidget(self.sp_son, 3, 2)
        preset = QtWidgets.QHBoxLayout()
        for ang in (0, 45, 90, 135, 180):
            b = QtWidgets.QPushButton(f"{ang}°")
            b.setFixedWidth(56)
            b.clicked.connect(lambda _=False, a=ang: self.sp_son.setValue(a))
            preset.addWidget(b)
        preset.addStretch(1)
        gs_.addWidget(QtWidgets.QLabel("云台预设"), 4, 0)
        gs_.addLayout(preset, 4, 1, 1, 2)
        gs_.addWidget(self._hint("Arcade 无转向舵机：舵机命令返回 UNSUPPORTED；follow 车的“舵机”为相机俯仰云台。"
                                 "脉宽会被固件夹到 cfg.Servo 标定端点。"), 5, 0, 1, 3)
        lay.addWidget(grp_s)

        # 快捷操作
        act = QtWidgets.QHBoxLayout()
        self.chk_cl = QtWidgets.QCheckBox("编码器速度闭环 (0x06)")
        self.chk_cl.setChecked(self.gs.closed_loop)
        self.chk_cl.toggled.connect(lambda on: self._safe(lambda: self.gs.set_closed_loop(on)))
        self.chk_tel = QtWidgets.QCheckBox("10Hz 遥测 (0x12)")
        self.chk_tel.setChecked(self.gs.telemetry_enabled)
        self.chk_tel.toggled.connect(lambda on: self._safe(lambda: self.gs.set_telemetry(on)))
        btn_yaw = QtWidgets.QPushButton("IMU 偏航清零")
        btn_yaw.clicked.connect(lambda: self._safe(self.gs.reset_yaw))
        btn_ping = QtWidgets.QPushButton("Ping + 同步状态")
        btn_ping.clicked.connect(self._on_ping_sync)
        for w in (self.chk_cl, self.chk_tel):
            act.addWidget(w)
        act.addStretch(1)
        for w in (btn_yaw, btn_ping):
            act.addWidget(w)
        lay.addLayout(act)
        return page

    # ------------------------------------------------------------------ Tab 2：视觉与树莓派
    def _build_tab_vision(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(8)

        self.lbl_agent = self._banner()
        self.lbl_agent.setText("未通过 udp:// 连接树莓派 car-agent（直连串口时可在本页下方直测二维云台）")
        lay.addWidget(self.lbl_agent)

        self.vision_canvas = VisionCanvas()
        lay.addWidget(self.vision_canvas, 1)

        grp_ctrl = QtWidgets.QGroupBox("树莓派控制权仲裁与在线调参（仅 udp:// 连 car-agent 时生效）")
        gl = QtWidgets.QGridLayout(grp_ctrl)
        gl.setSpacing(6)

        self.btn_own_vis = QtWidgets.QPushButton("树莓派视觉主导 (vision)")
        self.btn_own_vis.clicked.connect(lambda: self._safe(lambda: self.gs.set_agent_owner("vision")))
        self.btn_own_pc = QtWidgets.QPushButton("PC 远程接管 (pc)")
        self.btn_own_pc.clicked.connect(lambda: self._safe(lambda: self.gs.set_agent_owner("pc")))
        btn_rst_tr = QtWidgets.QPushButton("复位跟踪器 (回90°)")
        btn_rst_tr.clicked.connect(lambda: self._safe(self.gs.reset_agent_tracker))

        self.cmb_tmode = QtWidgets.QComboBox()
        self.cmb_tmode.addItems(["gimbal", "cascade", "chassis"])
        self.sp_ykp = QtWidgets.QDoubleSpinBox()
        self.sp_ykp.setRange(0, 200)
        self.sp_ykp.setValue(65.0)
        self.sp_ykd = QtWidgets.QDoubleSpinBox()
        self.sp_ykd.setRange(0, 100)
        self.sp_ykd.setValue(14.0)
        self.sp_pkp = QtWidgets.QDoubleSpinBox()
        self.sp_pkp.setRange(0, 200)
        self.sp_pkp.setValue(50.0)
        self.sp_pkd = QtWidgets.QDoubleSpinBox()
        self.sp_pkd.setRange(0, 100)
        self.sp_pkd.setValue(10.0)
        btn_apply_vis = QtWidgets.QPushButton("下发视觉参数")
        btn_apply_vis.setObjectName("btnPrimary")
        btn_apply_vis.clicked.connect(
            lambda: self._safe(
                lambda: self.gs.set_agent_vision(
                    track_mode=self.cmb_tmode.currentText(),
                    yaw_kp=self.sp_ykp.value(),
                    yaw_kd=self.sp_ykd.value(),
                    pitch_kp=self.sp_pkp.value(),
                    pitch_kd=self.sp_pkd.value(),
                )
            )
        )

        gl.addWidget(self.btn_own_vis, 0, 0, 1, 2)
        gl.addWidget(self.btn_own_pc, 0, 2, 1, 2)
        gl.addWidget(btn_rst_tr, 0, 4, 1, 2)

        gl.addWidget(QtWidgets.QLabel("模式"), 1, 0)
        gl.addWidget(self.cmb_tmode, 1, 1)
        gl.addWidget(QtWidgets.QLabel("Yaw Kp/Kd"), 1, 2)
        gl.addWidget(self.sp_ykp, 1, 3)
        gl.addWidget(self.sp_ykd, 1, 4)
        gl.addWidget(btn_apply_vis, 1, 5)

        gl.addWidget(QtWidgets.QLabel("Pitch Kp/Kd"), 2, 2)
        gl.addWidget(self.sp_pkp, 2, 3)
        gl.addWidget(self.sp_pkd, 2, 4)
        lay.addWidget(grp_ctrl)

        grp_gm = QtWidgets.QGroupBox("二维云台直测（CMD_STEERING_GIMBAL 0x04，直连串口或 PC 接管下可用）")
        hg = QtWidgets.QHBoxLayout(grp_gm)
        self.sp_gm_p = self._make_spin(0, 180, 90, 72)
        self.sp_gm_y = self._make_spin(0, 180, 90, 72)
        btn_gm_send = QtWidgets.QPushButton("下发 Pitch/Yaw")
        btn_gm_send.clicked.connect(
            lambda: self._safe(lambda: self.gs.set_gimbal_angle(self.sp_gm_p.value(), self.sp_gm_y.value()))
        )
        btn_gm_mid = QtWidgets.QPushButton("双轴回中 90°")
        btn_gm_mid.clicked.connect(self._on_gimbal_center)
        for w in (QtWidgets.QLabel("Pitch°"), self.sp_gm_p, QtWidgets.QLabel("Yaw°"), self.sp_gm_y, btn_gm_send, btn_gm_mid):
            hg.addWidget(w)
        hg.addStretch(1)
        lay.addWidget(grp_gm)
        return page

    def _on_gimbal_center(self) -> None:
        self.sp_gm_p.setValue(90)
        self.sp_gm_y.setValue(90)
        self._safe(lambda: self.gs.set_gimbal_angle(90, 90))

    # ------------------------------------------------------------------ Tab 3：示波器
    def _build_tab_scope(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(8)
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

    # ------------------------------------------------------------------ Tab 3：PID 与标定
    def _build_tab_pid(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(8)
        self.banner_tune = self._banner()
        lay.addWidget(self.banner_tune)

        grp = QtWidgets.QGroupBox("三套固件 PID（整数定点，RAM 生效，断电恢复 config.go 默认值）")
        pg = QtWidgets.QGridLayout(grp)
        pg.setVerticalSpacing(10)
        hpi, lpid, spid = self.gs.heading_pi, self.gs.line_pid, self.gs.speed_pid
        self.sp_hkp, self.sp_hki, self.sp_hdb = (self._make_spin(0, 5000, hpi[0]), self._make_spin(0, 5000, hpi[1]),
                                                 self._make_spin(0, 2000, hpi[2]))
        self.sp_lkp, self.sp_lki, self.sp_lkd = (self._make_spin(0, 10000, lpid[0]), self._make_spin(0, 10000, lpid[1]),
                                                 self._make_spin(0, 10000, lpid[2]))
        self.sp_skp, self.sp_ski, self.sp_skd = (self._make_spin(0, 10000, spid[0]), self._make_spin(0, 10000, spid[1]),
                                                 self._make_spin(0, 10000, spid[2]))
        for c, t in enumerate(("控制环", "Kp", "Ki", "Kd / 死区(0.01°)", "")):
            lb = QtWidgets.QLabel(t)
            lb.setStyleSheet("color: #94a3b8;")
            pg.addWidget(lb, 0, c)
        btn_h = QtWidgets.QPushButton("下发航向 PI (0x08)")
        btn_h.setObjectName("btnTeal")
        btn_h.clicked.connect(lambda: self._safe(lambda: self.gs.set_heading_pi(
            self.sp_hkp.value(), self.sp_hki.value(), self.sp_hdb.value())))
        btn_l = QtWidgets.QPushButton("下发循迹 PID (0x03)")
        btn_l.setObjectName("btnPrimary")
        btn_l.clicked.connect(lambda: self._safe(lambda: self.gs.set_line_pid(
            self.sp_lkp.value(), self.sp_lki.value(), self.sp_lkd.value())))
        btn_s = QtWidgets.QPushButton("下发速度 PID (0x05)")
        btn_s.setObjectName("btnPrimary")
        btn_s.clicked.connect(lambda: self._safe(lambda: self.gs.set_speed_pid(
            self.sp_skp.value(), self.sp_ski.value(), self.sp_skd.value())))
        for r, (name, a, b, c, btn) in enumerate((
            ("Auto 航向保持 PI", self.sp_hkp, self.sp_hki, self.sp_hdb, btn_h),
            ("5 路循迹 Line PID", self.sp_lkp, self.sp_lki, self.sp_lkd, btn_l),
            ("编码器速度 Speed PID", self.sp_skp, self.sp_ski, self.sp_skd, btn_s),
        ), start=1):
            pg.addWidget(QtWidgets.QLabel(name), r, 0)
            pg.addWidget(a, r, 1)
            pg.addWidget(b, r, 2)
            pg.addWidget(c, r, 3)
            pg.addWidget(btn, r, 4)
        lay.addWidget(grp)

        grp_e = QtWidgets.QGroupBox("编码器量程标定（SetMaxPulses 0x07：100% PWM 时每 50ms 脉冲数）")
        he = QtWidgets.QHBoxLayout(grp_e)
        self.sp_mpl = self._make_spin(1, 65535, self.gs.max_pulses[0])
        self.sp_mpr = self._make_spin(1, 65535, self.gs.max_pulses[1])
        btn_mp = QtWidgets.QPushButton("下发 MaxPulses")
        btn_mp.setObjectName("btnPrimary")
        btn_mp.clicked.connect(lambda: self._safe(lambda: self.gs.set_max_pulses(self.sp_mpl.value(), self.sp_mpr.value())))
        self.chk_cl2 = QtWidgets.QCheckBox("闭环 (0x06)")
        self.chk_cl2.setChecked(self.gs.closed_loop)
        self.chk_cl2.toggled.connect(lambda on: self._safe(lambda: self.gs.set_closed_loop(on)))
        for w in (QtWidgets.QLabel("左 L"), self.sp_mpl, QtWidgets.QLabel("右 R"), self.sp_mpr, btn_mp, self.chk_cl2):
            he.addWidget(w)
        he.addStretch(1)
        lay.addWidget(grp_e)

        grp_at = QtWidgets.QGroupBox("速度环一键自动整定（FOPDT 辨识 + IMC 初值 + 闭环坐标下降）")
        vat = QtWidgets.QVBoxLayout(grp_at)
        bar = QtWidgets.QHBoxLayout()
        self.btn_at = QtWidgets.QPushButton("一键 Auto-Tune")
        self.btn_at.setObjectName("btnTeal")
        self.btn_at.clicked.connect(lambda: self._safe(self.gs.start_autotune))
        btn_ap = QtWidgets.QPushButton("应用最优 PID + MaxPulses")
        btn_ap.clicked.connect(self._on_apply_autotune)
        btn_go = QtWidgets.QPushButton("导出 config.go 片段")
        btn_go.clicked.connect(self._on_export_go)
        for w in (self.btn_at, btn_ap, btn_go):
            bar.addWidget(w)
        bar.addStretch(1)
        vat.addLayout(bar)
        self.lbl_tune = QtWidgets.QLabel("就绪")
        self.lbl_tune.setStyleSheet("color: #34d399; font-family: monospace;")
        self.lbl_tune.setWordWrap(True)
        vat.addWidget(self.lbl_tune)
        vat.addWidget(self._hint("实机整定会临时独占串口并自动重连；请把车轮架空。Demo/未连接时使用仿真电机模型。"))
        self.sc_tune = ScopeCanvas("Auto-Tune 闭环阶跃响应", 0, 200)
        vat.addWidget(self.sc_tune, 1)
        lay.addWidget(grp_at, 1)
        return page

    # ------------------------------------------------------------------ Tab 4：日志
    def _build_tab_log(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(8)
        bar = QtWidgets.QHBoxLayout()
        self.cmb_log = QtWidgets.QComboBox()
        for t in LOG_TAGS:
            self.cmb_log.addItem(t)
        self.chk_autoscroll = QtWidgets.QCheckBox("自动滚动")
        self.chk_autoscroll.setChecked(True)
        btn_clr = QtWidgets.QPushButton("清空日志")
        btn_clr.clicked.connect(self._on_clear_logs)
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
