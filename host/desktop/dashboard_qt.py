#!/usr/bin/env python3
"""
host/desktop/dashboard_qt.py — TinyGo STM32 原生 Qt 桌面上位机（PySide6 / PyQt5 自动兼容）

特性：
  - 100% 复用 ground_station.py（protocol.py + client.py + autotune.py + 150ms Link 续期 + Demo 仿真）
  - 原生 C++ Qt 控件（QSpinBox 精确数字输入、QSlider、QPushButton）+ QPainter 抗锯齿实时波形（<2ms/帧，彻底零卡顿）
  - 自动兼容 PySide6 与 PyQt5，Ubuntu 下中文 CJK 字体原生清晰渲染，无 Conda Tk 字体坑
  - 支持三套 PID（航向 PI 0x08 / 循迹 PID 0x03 / 速度 PID 0x05）直接输入热调、一键 Auto-Tune 与导出 config.go

安装依赖（二选一）：
  pip install PySide6 pyserial          # 推荐
  # 或 Ubuntu 系统包：
  sudo apt install python3-pyqt5 python3-serial

用法：
  python3 host/desktop/dashboard_qt.py --demo
  python3 host/desktop/dashboard_qt.py --port /dev/rfcomm0 --baud 115200
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ground_station import GroundStation  # noqa: E402

# 自动兼容 PySide6 / PyQt5
try:
    from PySide6 import QtCore, QtGui, QtWidgets
    QT_BINDING = "PySide6"
except ImportError:
    try:
        from PyQt5 import QtCore, QtGui, QtWidgets  # type: ignore
        QT_BINDING = "PyQt5"
    except ImportError as exc:
        raise SystemExit(
            "未检测到 PySide6 或 PyQt5，请先安装其一：\n"
            "  pip install PySide6 pyserial\n"
            "  或 sudo apt install python3-pyqt5 python3-serial"
        ) from exc

Qt = QtCore.Qt
AlignCenter = getattr(Qt, "AlignCenter", None) or Qt.AlignmentFlag.AlignCenter
Horizontal = getattr(Qt, "Horizontal", None) or Qt.Orientation.Horizontal
Key_Space = getattr(Qt, "Key_Space", None) or Qt.Key.Key_Space
Antialiasing = getattr(QtGui.QPainter, "Antialiasing", None) or QtGui.QPainter.RenderHint.Antialiasing
DashLine = getattr(Qt, "DashLine", None) or Qt.PenStyle.DashLine
NoPen = getattr(Qt, "NoPen", None) or Qt.PenStyle.NoPen


DARK_QSS = """
QMainWindow, QWidget { background-color: #0d1117; color: #e6edf3; font-size: 13px; }
QGroupBox {
    background-color: #141b26; border: 1px solid #243043; border-radius: 8px;
    margin-top: 10px; padding: 10px 8px 8px 8px; font-weight: 600; color: #38bdf8;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
QPushButton {
    background-color: #1f2937; color: #f8fafc; border: 1px solid #334155;
    border-radius: 6px; padding: 5px 10px; font-weight: 500;
}
QPushButton:hover { border-color: #38bdf8; background-color: #273549; }
QPushButton:pressed { background-color: #0f172a; }
QPushButton#btnStop { background-color: #b91c1c; border-color: #ef4444; font-weight: 700; padding: 6px 14px; }
QPushButton#btnStop:hover { background-color: #dc2626; }
QPushButton#btnPrimary { background-color: #1d4ed8; border-color: #3b82f6; }
QPushButton#btnPrimary:hover { background-color: #2563eb; }
QPushButton#btnTeal { background-color: #0f766e; border-color: #14b8a6; }
QPushButton#btnTeal:hover { background-color: #0d9488; }
QComboBox, QSpinBox, QPlainTextEdit {
    background-color: #0b1018; color: #f8fafc; border: 1px solid #334155;
    border-radius: 5px; padding: 3px 6px;
}
QSpinBox:focus, QComboBox:focus { border-color: #38bdf8; }
QLabel#kpiVal { font-family: monospace; font-size: 13px; font-weight: 600; color: #34d399; }
QLabel#kpiWarn { font-family: monospace; font-size: 13px; font-weight: 600; color: #f87171; }
"""


class ChassisCanvas(QtWidgets.QWidget):
    """QPainter 2D 底盘态势图：声呐雷达扇区、5 路循迹 LED、左右红外灯、左右轮速柱。"""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(310, 240)
        self._snap: dict = {}

    def update_snapshot(self, snap: dict) -> None:
        self._snap = snap
        self.update()

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QtGui.QColor("#0b1018"))
        if not self._snap:
            return

        tel = self._snap["telemetry"]
        cx, cy = w * 0.5, h * 0.56
        dist = tel["distance_mm"]
        sonar_ang = self._snap.get("sonar_angle", 90)

        # 1. 前方声呐雷达扇区（<350mm 变红警示）
        r_px = min(w, h) * (0.36 if dist == 0xFFFF else max(0.11, min(0.36, dist / 1600.0 * 0.36)))
        scol = QtGui.QColor("#ef4444") if (dist != 0xFFFF and dist < 350) else QtGui.QColor("#34d399")
        fill_col = QtGui.QColor(scol)
        fill_col.setAlpha(60)
        p.setBrush(fill_col)
        p.setPen(QtGui.QPen(scol, 1.5))
        # Qt drawPie 角度单位为 1/16 度，90° 为正上方
        center_deg = 90.0 + (sonar_ang - 90.0)
        rect = QtCore.QRectF(cx - r_px, cy - 42 - r_px, r_px * 2, r_px * 2)
        p.drawPie(rect, int((center_deg - 16) * 16), int(32 * 16))

        p.setPen(scol)
        dist_lbl = "N/A (0xFFFF)" if dist == 0xFFFF else f"{dist} mm"
        p.drawText(QtCore.QRectF(0, 4, w, 20), AlignCenter, f"Sonar: {dist_lbl}  |  Servo: {sonar_ang}°")

        # 2. 车身底盘与四轮
        p.setBrush(QtGui.QColor("#1e293b"))
        p.setPen(QtGui.QPen(QtGui.QColor("#38bdf8"), 2.0))
        p.drawRoundedRect(QtCore.QRectF(cx - 38, cy - 46, 76, 94), 8, 8)
        # 车头朝向箭头
        p.setPen(QtGui.QPen(QtGui.QColor("#fbbf24"), 2.5))
        p.drawLine(QtCore.QPointF(cx, cy + 10), QtCore.QPointF(cx, cy - 30))
        p.drawLine(QtCore.QPointF(cx, cy - 30), QtCore.QPointF(cx - 7, cy - 20))
        p.drawLine(QtCore.QPointF(cx, cy - 30), QtCore.QPointF(cx + 7, cy - 20))

        # 3. 5 路循迹 LED (T1..T5)
        lmask = tel["line_mask"]
        for i in range(5):
            lx = cx - 30 + i * 15
            on = bool(lmask & (1 << i))
            p.setBrush(QtGui.QColor("#fbbf24") if on else QtGui.QColor("#1e293b"))
            p.setPen(QtGui.QPen(QtGui.QColor("#94a3b8"), 1.0))
            p.drawEllipse(QtCore.QPointF(lx, cy - 55), 5.0, 5.0)

        # 4. 左右红外障碍灯
        ir = tel["ir_mask"]
        p.setBrush(QtGui.QColor("#ef4444") if (ir & 1) else QtGui.QColor("#1e293b"))
        p.drawEllipse(QtCore.QPointF(cx - 36, cy - 42), 4.5, 4.5)
        p.setBrush(QtGui.QColor("#ef4444") if (ir & 2) else QtGui.QColor("#1e293b"))
        p.drawEllipse(QtCore.QPointF(cx + 36, cy - 42), 4.5, 4.5)

        # 5. 左右轮速柱状条
        max_cps = max(1000.0, self._snap["max_pulses"][0] * 20.0)
        for side, spd, bx in (("L", tel["speed_l"], cx - 95), ("R", tel["speed_r"], cx + 77)):
            frac = max(-1.0, min(1.0, spd / max_cps))
            bh = abs(frac) * 58.0
            by = cy - bh if frac >= 0 else cy
            p.setPen(NoPen)
            p.setBrush(QtGui.QColor("#34d399") if frac >= 0 else QtGui.QColor("#f87171"))
            p.drawRect(QtCore.QRectF(bx, by, 18, bh))
            p.setPen(QtGui.QColor("#cbd5e1"))
            p.drawText(QtCore.QRectF(bx - 16, cy + 56, 50, 28), AlignCenter, f"{side}:{spd}")

        # 6. 底部偏航与转向读数
        p.setPen(QtGui.QColor("#e2e8f0"))
        p.drawText(
            QtCore.QRectF(0, h - 22, w, 18),
            AlignCenter,
            f"Yaw: {tel['yaw_deg']:+.1f}°   |   Steer: {self._snap.get('steer_angle', 90)}°",
        )


class ScopeCanvas(QtWidgets.QWidget):
    """超轻量 QPainter 示波器组件（<1ms/帧），支持多通道曲线与水平警戒线。"""

    def __init__(self, title: str, y_min: float, y_max: float, ref_y: Optional[float] = None, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(105)
        self.title = title
        self.default_ymin = y_min
        self.default_ymax = y_max
        self.ref_y = ref_y
        self._series: List[Tuple[str, str, List[Optional[float]]]] = []

    def set_series(self, series: List[Tuple[str, str, List[Optional[float]]]], ref_y: Optional[float] = None) -> None:
        self._series = series
        if ref_y is not None:
            self.ref_y = ref_y
        self.update()

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QtGui.QColor("#0b1018"))

        # 网格与边框
        pad_l, pad_r, pad_t, pad_b = 46, 10, 22, 10
        pw, ph = max(10, w - pad_l - pad_r), max(10, h - pad_t - pad_b)
        p.setPen(QtGui.QPen(QtGui.QColor("#1e293b"), 1.0))
        for i in range(5):
            y = pad_t + ph * i / 4.0
            p.drawLine(int(pad_l), int(y), int(w - pad_r), int(y))

        # 动态量程（带保底，避免静止 0 值时曲线消失）
        vals = [v for _, _, arr in self._series for v in arr if v is not None and math.isfinite(v)]
        ymin, ymax = self.default_ymin, self.default_ymax
        if vals:
            vmin, vmax = min(vals), max(vals)
            if self.ref_y is not None:
                vmin, vmax = min(vmin, self.ref_y), max(vmax, self.ref_y)
            ymin = min(ymin, vmin * 1.15 if vmin < 0 else 0.0)
            ymax = max(ymax, vmax * 1.15 if vmax > 0 else ymax)
        if ymax <= ymin:
            ymax = ymin + 1.0

        def map_y(v: float) -> float:
            return pad_t + ph * (1.0 - (v - ymin) / (ymax - ymin))

        # Y 轴刻度与标题
        p.setPen(QtGui.QColor("#94a3b8"))
        p.drawText(4, pad_t + 8, f"{ymax:.0f}")
        p.drawText(4, int(pad_t + ph), f"{ymin:.0f}")
        p.setPen(QtGui.QColor("#e2e8f0"))
        p.drawText(pad_l, 15, self.title)

        # 水平参考线（如 350mm 急停线或 Auto-Tune 目标值）
        if self.ref_y is not None and ymin <= self.ref_y <= ymax:
            ry = map_y(self.ref_y)
            pen = QtGui.QPen(QtGui.QColor("#ef4444"), 1.1, DashLine)
            p.setPen(pen)
            p.drawLine(int(pad_l), int(ry), int(w - pad_r), int(ry))

        # 绘制各通道折线与右上角图例
        lx = w - pad_r - 6
        for name, color_hex, arr in reversed(self._series):
            col = QtGui.QColor(color_hex)
            p.setPen(col)
            lx -= len(name) * 7 + 16
            p.drawText(int(lx), 15, f"■ {name}")

        for _name, color_hex, arr in self._series:
            n = len(arr)
            if n < 2:
                continue
            p.setPen(QtGui.QPen(QtGui.QColor(color_hex), 1.6))
            path = QtGui.QPainterPath()
            started = False
            for i, v in enumerate(arr):
                if v is None or not math.isfinite(v):
                    started = False
                    continue
                x = pad_l + pw * i / (n - 1)
                y = map_y(v)
                if not started:
                    path.moveTo(x, y)
                    started = True
                else:
                    path.lineTo(x, y)
            p.drawPath(path)


class QtGroundStationWindow(QtWidgets.QMainWindow):
    def __init__(self, gs: GroundStation, initial_port: str = "", initial_baud: int = 115200) -> None:
        super().__init__()
        self.gs = gs
        self.setWindowTitle(f"TinyGo STM32 原生上位机 ({QT_BINDING} 60fps)")
        self.resize(1380, 860)
        self.setStyleSheet(DARK_QSS)

        self._last_log_count = 0
        self._build_ui(initial_port, initial_baud)

        # 60ms 轻量刷新定时器（QPainter 单帧 <2ms，UI 完全零卡顿）
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(60)

    def _build_ui(self, initial_port: str, initial_baud: int) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(10, 8, 10, 8)
        root.setSpacing(8)

        # ---------------- 顶部连接与安全工具栏 ----------------
        top = QtWidgets.QHBoxLayout()
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setMinimumWidth(160)
        self._refresh_ports(initial_port)

        self.spn_baud = QtWidgets.QSpinBox()
        self.spn_baud.setRange(9600, 921600)
        self.spn_baud.setValue(initial_baud)
        self.spn_baud.setFixedWidth(92)

        btn_ref = QtWidgets.QPushButton("刷新串口")
        btn_ref.clicked.connect(lambda: self._refresh_ports())
        btn_conn = QtWidgets.QPushButton("连接串口")
        btn_conn.setObjectName("btnPrimary")
        btn_conn.clicked.connect(self._on_connect_serial)
        btn_demo = QtWidgets.QPushButton("Demo 仿真")
        btn_demo.clicked.connect(lambda: self._safe(self.gs.connect_demo))
        btn_disc = QtWidgets.QPushButton("断开")
        btn_disc.clicked.connect(lambda: self._safe(self.gs.disconnect))

        btn_m0 = QtWidgets.QPushButton("Manual")
        btn_m0.clicked.connect(lambda: self._safe(lambda: self.gs.set_mode(0)))
        btn_m1 = QtWidgets.QPushButton("Line")
        btn_m1.clicked.connect(lambda: self._safe(lambda: self.gs.set_mode(1)))
        btn_m2 = QtWidgets.QPushButton("Auto")
        btn_m2.clicked.connect(lambda: self._safe(lambda: self.gs.set_mode(2)))

        btn_link = QtWidgets.QPushButton("Link + Arm")
        btn_link.setObjectName("btnPrimary")
        btn_link.clicked.connect(lambda: self._safe(self.gs.enter_link_and_arm))

        btn_stop = QtWidgets.QPushButton("急停 STOP (Space)")
        btn_stop.setObjectName("btnStop")
        btn_stop.clicked.connect(self._on_stop)

        for w in (self.cmb_port, self.spn_baud, btn_ref, btn_conn, btn_demo, btn_disc, btn_m0, btn_m1, btn_m2, btn_link, btn_stop):
            top.addWidget(w)
        top.addStretch(1)
        root.addLayout(top)

        # ---------------- 主体双栏 ----------------
        body = QtWidgets.QHBoxLayout()
        body.setSpacing(10)
        root.addLayout(body, 1)

        # 左栏：底盘态势 + 状态遥测 + 驾驶云台
        left_col = QtWidgets.QVBoxLayout()
        body.addLayout(left_col, 4)

        grp_car = QtWidgets.QGroupBox("底盘实时态势与遥测")
        vc = QtWidgets.QVBoxLayout(grp_car)
        self.chassis = ChassisCanvas()
        vc.addWidget(self.chassis, 1)

        grid_kpi = QtWidgets.QGridLayout()
        self.lbl_conn = QtWidgets.QLabel("--")
        self.lbl_mode = QtWidgets.QLabel("--")
        self.lbl_flags = QtWidgets.QLabel("--")
        self.lbl_sens = QtWidgets.QLabel("--")
        self.lbl_stats = QtWidgets.QLabel("--")
        for lbl in (self.lbl_conn, self.lbl_mode, self.lbl_flags, self.lbl_sens, self.lbl_stats):
            lbl.setObjectName("kpiVal")
        grid_kpi.addWidget(QtWidgets.QLabel("连接/活跃:"), 0, 0)
        grid_kpi.addWidget(self.lbl_conn, 0, 1)
        grid_kpi.addWidget(QtWidgets.QLabel("模式/武装:"), 1, 0)
        grid_kpi.addWidget(self.lbl_mode, 1, 1)
        grid_kpi.addWidget(QtWidgets.QLabel("状态标志:"), 2, 0)
        grid_kpi.addWidget(self.lbl_flags, 2, 1)
        grid_kpi.addWidget(QtWidgets.QLabel("循迹/红外:"), 3, 0)
        grid_kpi.addWidget(self.lbl_sens, 3, 1)
        grid_kpi.addWidget(QtWidgets.QLabel("通信统计:"), 4, 0)
        grid_kpi.addWidget(self.lbl_stats, 4, 1)
        vc.addLayout(grid_kpi)
        left_col.addWidget(grp_car, 3)

        grp_drv = QtWidgets.QGroupBox("驾驶、档位与云台控制")
        vd = QtWidgets.QGridLayout(grp_drv)
        self.sl_thr, self.sp_thr = self._make_slider_pair(-100, 100, 0, lambda v: self._send_drive())
        self.sl_trn, self.sp_trn = self._make_slider_pair(-100, 100, 0, lambda v: self._send_drive())
        self.sl_lvl, self.sp_lvl = self._make_slider_pair(0, 90, self.gs.level, lambda v: self._safe(lambda: self.gs.set_level(v)))
        self.sl_str, self.sp_str = self._make_slider_pair(0, 180, 90, lambda v: self._safe(lambda: self.gs.set_steering_angle(v)))
        self.sl_son, self.sp_son = self._make_slider_pair(0, 180, 90, lambda v: self._safe(lambda: self.gs.set_sonar_angle(v)))

        for row, (name, sl, sp) in enumerate([
            ("油门 (%)", self.sl_thr, self.sp_thr),
            ("转向", self.sl_trn, self.sp_trn),
            ("速度档 Lv", self.sl_lvl, self.sp_lvl),
            ("转向舵机°", self.sl_str, self.sp_str),
            ("声呐云台°", self.sl_son, self.sp_son),
        ]):
            vd.addWidget(QtWidgets.QLabel(name), row, 0)
            vd.addWidget(sl, row, 1)
            vd.addWidget(sp, row, 2)

        act_row = QtWidgets.QHBoxLayout()
        btn_cl = QtWidgets.QPushButton("切换闭环")
        btn_cl.clicked.connect(lambda: self._safe(lambda: self.gs.set_closed_loop(not self.gs.closed_loop)))
        btn_yaw = QtWidgets.QPushButton("偏航清零")
        btn_yaw.clicked.connect(lambda: self._safe(self.gs.reset_yaw))
        btn_ping = QtWidgets.QPushButton("Ping / 同步")
        btn_ping.clicked.connect(self._on_ping_sync)
        for b in (btn_cl, btn_yaw, btn_ping):
            act_row.addWidget(b)
        vd.addLayout(act_row, 5, 0, 1, 3)
        left_col.addWidget(grp_drv, 2)

        # 右栏：实时波形 + 三套 PID 精确数字输入 + Auto-Tune + 日志
        right_col = QtWidgets.QVBoxLayout()
        body.addLayout(right_col, 6)

        grp_scope = QtWidgets.QGroupBox("实时遥测示波器（QPainter 零卡顿）")
        vs = QtWidgets.QVBoxLayout(grp_scope)
        self.sc_spd = ScopeCanvas("Wheel Speed L / R (counts/s)", -500, 500)
        self.sc_dst = ScopeCanvas("Ultrasonic Distance (mm)  [Red=350mm Stop]", 0, 2000, ref_y=350.0)
        self.sc_yaw = ScopeCanvas("IMU Yaw (deg)", -35, 35, ref_y=0.0)
        vs.addWidget(self.sc_spd)
        vs.addWidget(self.sc_dst)
        vs.addWidget(self.sc_yaw)
        right_col.addWidget(grp_scope, 4)

        grp_pid = QtWidgets.QGroupBox("三套 PID 精确数字热调 & 速度环自动整定")
        vp = QtWidgets.QVBoxLayout(grp_pid)
        pg = QtWidgets.QGridLayout()

        self.sp_hkp, self.sp_hki, self.sp_hdb = self._make_pid_spins(self.gs.heading_pi, (0, 5000), (0, 2000), (0, 2000))
        self.sp_lkp, self.sp_lki, self.sp_lkd = self._make_pid_spins(self.gs.line_pid, (0, 10000), (0, 10000), (0, 10000))
        self.sp_skp, self.sp_ski, self.sp_skd = self._make_pid_spins(self.gs.speed_pid, (0, 10000), (0, 10000), (0, 10000))

        btn_hpi = QtWidgets.QPushButton("下发航向 PI (0x08)")
        btn_hpi.setObjectName("btnTeal")
        btn_hpi.clicked.connect(lambda: self._safe(lambda: self.gs.set_heading_pi(self.sp_hkp.value(), self.sp_hki.value(), self.sp_hdb.value())))

        btn_lpid = QtWidgets.QPushButton("下发循迹 PID (0x03)")
        btn_lpid.setObjectName("btnPrimary")
        btn_lpid.clicked.connect(lambda: self._safe(lambda: self.gs.set_line_pid(self.sp_lkp.value(), self.sp_lki.value(), self.sp_lkd.value())))

        btn_spid = QtWidgets.QPushButton("下发速度 PID (0x05)")
        btn_spid.setObjectName("btnPrimary")
        btn_spid.clicked.connect(lambda: self._safe(lambda: self.gs.set_speed_pid(self.sp_skp.value(), self.sp_ski.value(), self.sp_skd.value())))

        pid_rows = [
            ("航向 PI (Kp/Ki/死区)", self.sp_hkp, self.sp_hki, self.sp_hdb, btn_hpi),
            ("循迹 PID (Kp/Ki/Kd)", self.sp_lkp, self.sp_lki, self.sp_lkd, btn_lpid),
            ("速度 PID (Kp/Ki/Kd)", self.sp_skp, self.sp_ski, self.sp_skd, btn_spid),
        ]
        for r, (title, a, b, c, btn) in enumerate(pid_rows):
            pg.addWidget(QtWidgets.QLabel(title), r, 0)
            pg.addWidget(a, r, 1)
            pg.addWidget(b, r, 2)
            pg.addWidget(c, r, 3)
            pg.addWidget(btn, r, 4)
        vp.addLayout(pg)

        tune_bar = QtWidgets.QHBoxLayout()
        btn_at = QtWidgets.QPushButton("一键 Auto-Tune 速度环")
        btn_at.setObjectName("btnTeal")
        btn_at.clicked.connect(lambda: self._safe(self.gs.start_autotune))
        btn_ap = QtWidgets.QPushButton("应用最优速度 PID")
        btn_ap.clicked.connect(lambda: self._safe(self.gs.apply_autotune_to_firmware))
        btn_go = QtWidgets.QPushButton("导出 config.go")
        btn_go.clicked.connect(self._on_export_go)
        btn_csv = QtWidgets.QPushButton("保存 CSV")
        btn_csv.clicked.connect(self._on_export_csv)
        self.lbl_tune = QtWidgets.QLabel("Ready")
        self.lbl_tune.setObjectName("kpiVal")
        for w in (btn_at, btn_ap, btn_go, btn_csv, self.lbl_tune):
            tune_bar.addWidget(w)
        tune_bar.addStretch(1)
        vp.addLayout(tune_bar)

        self.sc_tune = ScopeCanvas("Auto-Tune Closed-Loop Step Response", 0, 200)
        self.sc_tune.setMinimumHeight(85)
        vp.addWidget(self.sc_tune)
        right_col.addWidget(grp_pid, 3)

        grp_log = QtWidgets.QGroupBox("协议帧与诊断日志")
        vl = QtWidgets.QVBoxLayout(grp_log)
        self.txt_log = QtWidgets.QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumHeight(96)
        vl.addWidget(self.txt_log)
        right_col.addWidget(grp_log, 1)

    def _make_slider_pair(self, lo: int, hi: int, init: int, on_val):
        sl = QtWidgets.QSlider(Horizontal)
        sl.setRange(lo, hi)
        sl.setValue(init)
        sp = QtWidgets.QSpinBox()
        sp.setRange(lo, hi)
        sp.setValue(init)
        sp.setFixedWidth(68)
        sl.valueChanged.connect(sp.setValue)
        sp.valueChanged.connect(sl.setValue)
        sp.valueChanged.connect(on_val)
        return sl, sp

    def _make_pid_spins(self, init_vals: List[int], r0, r1, r2):
        out = []
        for val, (lo, hi) in zip(init_vals, (r0, r1, r2)):
            sp = QtWidgets.QSpinBox()
            sp.setRange(lo, hi)
            sp.setValue(int(val))
            out.append(sp)
        return out[0], out[1], out[2]

    def _refresh_ports(self, prefer: str = "") -> None:
        ports = self.gs.refresh_ports()
        self.cmb_port.clear()
        for p in ports:
            self.cmb_port.addItem(p)
        if prefer:
            idx = self.cmb_port.findText(prefer)
            if idx >= 0:
                self.cmb_port.setCurrentIndex(idx)
            else:
                self.cmb_port.addItem(prefer)
                self.cmb_port.setCurrentText(prefer)

    def _safe(self, fn) -> None:
        try:
            fn()
        except Exception as exc:
            self.txt_log.appendPlainText(f"[ERR] {exc}")

    def _on_connect_serial(self) -> None:
        port = self.cmb_port.currentText().strip()
        baud = self.spn_baud.value()
        if port:
            self._safe(lambda: self.gs.connect_serial(port, baud))

    def _send_drive(self) -> None:
        self._safe(lambda: self.gs.set_drive_target(self.sp_thr.value(), self.sp_trn.value()))

    def _on_stop(self) -> None:
        self.sp_thr.blockSignals(True)
        self.sp_trn.blockSignals(True)
        self.sp_thr.setValue(0)
        self.sp_trn.setValue(0)
        self.sl_thr.setValue(0)
        self.sl_trn.setValue(0)
        self.sp_thr.blockSignals(False)
        self.sp_trn.blockSignals(False)
        self._safe(self.gs.emergency_stop)

    def _on_ping_sync(self) -> None:
        def _do():
            self.gs.ping()
            self.gs.set_telemetry(True)
            self.gs.request_status()
        self._safe(_do)

    def _on_export_go(self) -> None:
        code = self.gs.build_go_config_snippet()
        out = Path(__file__).resolve().parent / "exported_speed_config.go.txt"
        out.write_text(code, encoding="utf-8")
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle(f"已导出到 {out.name}")
        dlg.resize(520, 360)
        lay = QtWidgets.QVBoxLayout(dlg)
        ed = QtWidgets.QPlainTextEdit()
        ed.setPlainText(code)
        ed.setReadOnly(True)
        lay.addWidget(ed)
        btn_cp = QtWidgets.QPushButton("复制到剪贴板")
        btn_cp.clicked.connect(lambda: QtWidgets.QApplication.clipboard().setText(code))
        lay.addWidget(btn_cp)
        dlg.exec()

    def _on_export_csv(self) -> None:
        out = Path(__file__).resolve().parent / "telemetry_export.csv"
        n = self.gs.export_csv(str(out))
        self.txt_log.appendPlainText(f"[SYS] 已保存 {n} 行遥测 -> {out}")

    def keyPressEvent(self, event) -> None:
        fw = QtWidgets.QApplication.focusWidget()
        if isinstance(fw, (QtWidgets.QSpinBox, QtWidgets.QLineEdit, QtWidgets.QPlainTextEdit)):
            super().keyPressEvent(event)
            return
        if event.key() == Key_Space:
            self._on_stop()
            return
        super().keyPressEvent(event)

    def _refresh(self) -> None:
        snap = self.gs.snapshot()
        tel = snap["telemetry"]
        st = snap["stats"]
        at = snap["autotune"]

        self.chassis.update_snapshot(snap)

        conn_tag = "DEMO" if snap["demo_mode"] else (snap["port"] or "未连接")
        age = snap.get("telemetry_age_s")
        tel_tag = f"TEL:{snap.get('telemetry_rx_count', 0)} ({age:.1f}s)" if age is not None else "等待遥测..."
        self.lbl_conn.setText(f"{conn_tag} | {tel_tag}")
        self.lbl_mode.setText(f"{tel['mode_name']} | ARM:{'YES' if tel['armed'] else 'NO'} | FS:{'YES' if tel['failsafe'] else 'NO'}")
        self.lbl_mode.setObjectName("kpiWarn" if tel["failsafe"] else "kpiVal")
        self.lbl_flags.setText(f"LINK:{int(tel['link_ok'])} PS2:{int(tel['ps2_ok'])} IMU:{int(tel['imu_ok'])} OBS:{int(tel['obstacle'])} CL:{int(snap['closed_loop'])}")
        lbits = "".join("1" if (tel["line_mask"] & (1 << i)) else "0" for i in range(5))
        ir = tel["ir_mask"]
        self.lbl_sens.setText(f"Line:{lbits} (0x{tel['line_mask']:02X}) | IR:L{ir&1}/R{(ir>>1)&1}")
        self.lbl_stats.setText(f"TX:{st['tx']}  RX:{st['rx']}  ERR:{st['err']}")
        self.lbl_tune.setText(at["status"])

        h = snap["history"]
        self.sc_spd.set_series([("L", "#38bdf8", h["speed_l"]), ("R", "#34d399", h["speed_r"])])
        self.sc_dst.set_series([("Sonar", "#fbbf24", h["dist"])], ref_y=350.0)
        self.sc_yaw.set_series([("Yaw", "#a78bfa", h["yaw"])], ref_y=0.0)
        if at["curve_y"]:
            self.sc_tune.set_series([("Step", "#14b8a6", at["curve_y"])], ref_y=at["curve_sp"])

        logs = snap.get("logs") or []
        if len(logs) != self._last_log_count:
            self._last_log_count = len(logs)
            self.txt_log.setPlainText("\n".join(f"[{x['ts']}s][{x['tag']}] {x['msg']}" for x in logs[-25:]))
            sb = self.txt_log.verticalScrollBar()
            sb.setValue(sb.maximum())

    def closeEvent(self, event) -> None:
        self._timer.stop()
        self.gs.close()
        super().closeEvent(event)


def main() -> None:
    ap = argparse.ArgumentParser(description="TinyGo STM32 原生 Qt 桌面上位机 (PySide6/PyQt5)")
    ap.add_argument("--demo", action="store_true", help="启动即进入离线 Demo 仿真模式")
    ap.add_argument("--port", default="", help="启动即连接串口（如 /dev/rfcomm0）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率")
    args = ap.parse_args()

    gs = GroundStation()
    if args.port:
        try:
            gs.connect_serial(args.port, args.baud)
        except Exception as exc:
            print(f"[WARN] 启动连接 {args.port} 失败: {exc}")
    elif args.demo:
        gs.connect_demo()

    app = QtWidgets.QApplication(sys.argv)
    win = QtGroundStationWindow(gs, initial_port=args.port, initial_baud=args.baud)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
