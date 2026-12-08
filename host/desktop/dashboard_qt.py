#!/usr/bin/env python3
"""
host/desktop/dashboard_qt.py — TinyGo STM32 原生 Qt 桌面上位机（PySide6 / PyQt5 双兼容）

设计原则：界面上每一个控件都 1:1 对应固件真实存在的协议命令与权限规则
（firmware/comm/commander.go + pkg/protocol），不做“OK 但无动作”的假按钮。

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
import math
import sys
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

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
            "  sudo apt install -y python3-pyqt5 python3-serial\n"
            "  然后用 /usr/bin/python3 host/desktop/dashboard_qt.py 启动"
        ) from exc


def _qenum(owner, name: str, group: str):
    """兼容 PyQt5 扁平枚举（Qt.AlignCenter）与 PySide6/PyQt6 作用域枚举（Qt.AlignmentFlag.AlignCenter）。"""
    val = getattr(owner, name, None)
    if val is None:
        val = getattr(getattr(owner, group), name)
    return val


Qt = QtCore.Qt
AlignCenter = _qenum(Qt, "AlignCenter", "AlignmentFlag")
AlignLeft = _qenum(Qt, "AlignLeft", "AlignmentFlag")
AlignVCenter = _qenum(Qt, "AlignVCenter", "AlignmentFlag")
Horizontal = _qenum(Qt, "Horizontal", "Orientation")
LeftButton = _qenum(Qt, "LeftButton", "MouseButton")
DashLine = _qenum(Qt, "DashLine", "PenStyle")
DotLine = _qenum(Qt, "DotLine", "PenStyle")
NoPen = _qenum(Qt, "NoPen", "PenStyle")
NoBrush = _qenum(Qt, "NoBrush", "BrushStyle")
NoFocus = _qenum(Qt, "NoFocus", "FocusPolicy")
ClickFocus = _qenum(Qt, "ClickFocus", "FocusPolicy")
Antialiasing = _qenum(QtGui.QPainter, "Antialiasing", "RenderHint")
EV_KEY_PRESS = _qenum(QtCore.QEvent, "KeyPress", "Type")
EV_KEY_RELEASE = _qenum(QtCore.QEvent, "KeyRelease", "Type")

KEY = {name: _qenum(Qt, name, "Key") for name in (
    "Key_Space", "Key_W", "Key_A", "Key_S", "Key_D", "Key_Up", "Key_Down", "Key_Left", "Key_Right",
)}
DRIVE_KEYS = {
    KEY["Key_W"]: "fwd", KEY["Key_Up"]: "fwd",
    KEY["Key_S"]: "back", KEY["Key_Down"]: "back",
    KEY["Key_A"]: "left", KEY["Key_Left"]: "left",
    KEY["Key_D"]: "right", KEY["Key_Right"]: "right",
}

MODE_LABELS = {0: "RC 遥控", 1: "AutoLine 循迹", 2: "AutoAvoid 避障", 3: "Offboard 外部"}
MODE_COLORS = {0: "#1d4ed8", 1: "#7c3aed", 2: "#b45309", 3: "#0f766e"}
LINE_WEIGHTS = (-200, -100, 0, 100, 200)  # 与 firmware/control/line.go lineWeights 一致
SONAR_STOP_MM = 350                       # 与 firmware/app/follow/gate.go / AutoAvoid 避障阈值一致
SEND_COALESCE_MS = 60                     # 滑条/摇杆写入合并节流周期
LOG_TAGS = ("ALL", "TX", "RX", "ERR", "WARN", "TUNE", "SYS", "RAW")


DARK_QSS = """
QMainWindow, QDialog { background-color: #0d1117; }
QWidget { color: #e6edf3; font-size: 13px; }
QAbstractItemView { background-color: #0b1018; color: #e6edf3; selection-background-color: #1d4ed8; }
QToolTip { background-color: #1e293b; color: #e6edf3; border: 1px solid #334155; padding: 4px; }
QGroupBox {
    background-color: #141b26; border: 1px solid #243043; border-radius: 8px;
    margin-top: 12px; padding: 12px 10px 10px 10px; font-weight: 600; color: #38bdf8;
}
QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 6px; }
QTabWidget::pane { border: 1px solid #243043; border-radius: 8px; background-color: #111824; top: -1px; }
QTabBar::tab {
    background-color: #161f2e; color: #94a3b8; border: 1px solid #243043;
    border-bottom: none; border-top-left-radius: 7px; border-top-right-radius: 7px;
    padding: 8px 18px; margin-right: 4px; font-weight: 600;
}
QTabBar::tab:selected { background-color: #1d4ed8; color: #ffffff; border-color: #3b82f6; }
QTabBar::tab:hover:!selected { background-color: #1f2b3e; color: #e6edf3; }
QPushButton {
    background-color: #1f2937; color: #f8fafc; border: 1px solid #334155;
    border-radius: 6px; padding: 6px 12px; font-weight: 500;
}
QPushButton:hover { border-color: #38bdf8; background-color: #273549; }
QPushButton:pressed { background-color: #0f172a; }
QPushButton:checked { background-color: #1d4ed8; border-color: #60a5fa; color: #ffffff; font-weight: 700; }
QPushButton:disabled { color: #475569; border-color: #1e293b; }
QPushButton#btnStop { background-color: #b91c1c; border-color: #ef4444; font-weight: 800; padding: 7px 18px; }
QPushButton#btnStop:hover { background-color: #dc2626; }
QPushButton#btnPrimary { background-color: #1d4ed8; border-color: #3b82f6; font-weight: 600; }
QPushButton#btnPrimary:hover { background-color: #2563eb; }
QPushButton#btnArm { background-color: #15803d; border-color: #22c55e; font-weight: 700; }
QPushButton#btnArm:hover { background-color: #16a34a; }
QPushButton#btnTeal { background-color: #0f766e; border-color: #14b8a6; font-weight: 600; }
QPushButton#btnTeal:hover { background-color: #0d9488; }
QComboBox, QSpinBox, QPlainTextEdit {
    background-color: #0b1018; color: #f8fafc; border: 1px solid #334155;
    border-radius: 6px; padding: 4px 8px;
}
QSpinBox:focus, QComboBox:focus { border-color: #38bdf8; }
QCheckBox { spacing: 6px; }
QSlider::groove:horizontal { height: 6px; background: #1e293b; border-radius: 3px; }
QSlider::handle:horizontal { background: #38bdf8; width: 16px; margin: -6px 0; border-radius: 8px; }
QSlider::sub-page:horizontal { background: #1d4ed8; border-radius: 3px; }
QFrame#metricCard { background-color: #0b1018; border: 1px solid #223045; border-radius: 8px; }
QLabel#banner { border-radius: 7px; padding: 7px 10px; font-weight: 600; }
QLabel#hint { color: #94a3b8; font-size: 12px; }
QSplitter::handle { background-color: #0d1117; }
"""


def pill_style(bg: str, fg: str = "#ffffff", border: str = "") -> str:
    bd = border or bg
    return (
        f"background-color: {bg}; color: {fg}; border: 1px solid {bd}; "
        "border-radius: 11px; padding: 3px 10px; font-weight: 700; font-size: 12px;"
    )


PILL_OFF = pill_style("#1e293b", "#94a3b8", "#334155")
PILL_OK = pill_style("#065f46", "#d1fae5", "#10b981")
PILL_WARN = pill_style("#78350f", "#fef3c7", "#f59e0b")
PILL_BAD = pill_style("#b91c1c", "#ffffff", "#f87171")
PILL_INFO = pill_style("#1e3a8a", "#dbeafe", "#3b82f6")
CARD_VAL_STYLE = "font-size: 16px; font-weight: 700; font-family: monospace; background: transparent; "

BANNER_STYLES = {
    "ok": "background-color: #052e1f; color: #6ee7b7; border: 1px solid #10b981;",
    "warn": "background-color: #3b2405; color: #fcd34d; border: 1px solid #f59e0b;",
    "bad": "background-color: #3f0d0d; color: #fca5a5; border: 1px solid #ef4444;",
    "info": "background-color: #0c1f3f; color: #93c5fd; border: 1px solid #3b82f6;",
    "off": "background-color: #111827; color: #94a3b8; border: 1px solid #334155;",
}


def line_error(mask: int) -> Optional[int]:
    """复现 firmware/control/line.go LineError：有效路的权重整数平均；全灭返回 None。"""
    active = [LINE_WEIGHTS[i] for i in range(5) if mask & (1 << i)]
    if not active:
        return None
    return int(sum(active) / len(active))


def permission_state(snap: dict) -> Tuple[str, str, bool, bool]:
    """按固件 control.HostAllows 规则推导当前权限。

    返回 (level, text, drive_ok, tune_ok)：
      PERM_DRIVE：mode==Offboard 且 armed（否则 SetDrive/SetWheel 返回 UNSUPPORTED / NOT_ARMED）
      PERM_TUNE ：!armed 或 mode==Offboard（否则调参/舵机/Level 返回 BUSY）
    """
    if not snap.get("connected"):
        return "off", "未连接：控件仅本地预览，不会下发任何帧。", False, False
    tel = snap["telemetry"]
    offboard = tel["mode"] == 3
    armed = tel["armed"]
    tune_ok = (not armed) or offboard
    if tel["failsafe"] and not armed:
        return "bad", "FAILSAFE：固件已因超时/急停解除武装。确认安全后点击「Offboard + Arm」重新进入。", False, True
    if offboard and armed:
        if snap.get("uart_drive"):
            return ("ok", "PERM_DRIVE ✔ Offboard+Armed：摇杆/键盘/轮控实时生效（150ms 保活，固件 500ms 无帧自动停车）；"
                    "调参与舵机标定同样允许。", True, True)
        return "warn", "Offboard+Armed，但上位机驾驶保活未开启：点击「Offboard + Arm」开启 150ms 续期。", False, True
    if offboard:
        return "warn", "Offboard 但未武装：驾驶命令将返回 NOT_ARMED；调参/舵机允许。点击「Offboard + Arm」开始驾驶。", False, True
    if not armed:
        return ("info", f"{tel['mode_name']} 未武装：PERM_TUNE ✔ 可调参、舵机/云台标定、Level；"
                "驾驶需切到 Offboard 并武装。", False, True)
    return ("bad", f"{tel['mode_name']} 已武装（PS2/板载控制中）：调参/舵机返回 BUSY，驾驶返回 UNSUPPORTED。"
            "先解除武装或切到 Offboard。", False, tune_ok)


# ============================================================================ 自绘控件
class JoystickPad(QtWidgets.QWidget):
    """2D 弹簧回中虚拟摇杆：上推 = 油门正，右推 = 右转正。松手立即回到 (0, 0)，可选 Hold 锁定。"""

    DEADZONE = 0.06

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(220, 220)
        self.setFocusPolicy(ClickFocus)  # 点击摇杆即把焦点从输入框移走，键盘驾驶立即可用
        self.on_change: Optional[Callable[[int, int, bool], None]] = None  # (turn, throttle, released)
        self.hold = False
        self.live = False  # 是否处于 PERM_DRIVE（仅影响绘制颜色/提示）
        self._x = 0.0
        self._y = 0.0
        self._dragging = False
        self._external = False

    # ---- 公共接口
    def value(self) -> Tuple[int, int]:
        return int(round(self._x * 100)), int(round(self._y * 100))

    def set_external(self, turn: int, throttle: int) -> None:
        """键盘驾驶时同步显示外部输入（不触发回调）。"""
        if self._dragging:
            return
        self._external = bool(turn or throttle)
        self._x = max(-1.0, min(1.0, turn / 100.0))
        self._y = max(-1.0, min(1.0, throttle / 100.0))
        self.update()

    def recenter(self, notify: bool = True) -> None:
        self._x = self._y = 0.0
        self._dragging = False
        self._external = False
        self.update()
        if notify and self.on_change:
            self.on_change(0, 0, True)

    # ---- 几何
    def _geom(self) -> Tuple[float, float, float]:
        w, h = self.width(), self.height()
        r = min(w, h) * 0.5 - 28
        return w * 0.5, h * 0.5, max(20.0, r)

    def _set_from_pos(self, pos) -> None:
        cx, cy, r = self._geom()
        dx = (pos.x() - cx) / r
        dy = -(pos.y() - cy) / r
        mag = math.hypot(dx, dy)
        if mag > 1.0:
            dx, dy = dx / mag, dy / mag
        if abs(dx) < self.DEADZONE:
            dx = 0.0
        if abs(dy) < self.DEADZONE:
            dy = 0.0
        self._x, self._y = dx, dy
        self.update()
        if self.on_change:
            t, thr = self.value()
            self.on_change(t, thr, False)

    @staticmethod
    def _event_pos(ev):
        return ev.position() if hasattr(ev, "position") else ev.pos()

    def mousePressEvent(self, ev) -> None:
        if ev.button() == LeftButton:
            self._dragging = True
            self._external = False
            self._set_from_pos(self._event_pos(ev))

    def mouseMoveEvent(self, ev) -> None:
        if self._dragging:
            self._set_from_pos(self._event_pos(ev))

    def mouseReleaseEvent(self, ev) -> None:
        if ev.button() == LeftButton and self._dragging:
            self._dragging = False
            if not self.hold:
                self.recenter(notify=True)

    def paintEvent(self, _ev) -> None:
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing)
        cx, cy, r = self._geom()
        p.fillRect(self.rect(), QtGui.QColor("#0b1018"))
        ring = QtGui.QColor("#10b981") if self.live else QtGui.QColor("#475569")

        p.setPen(QtGui.QPen(ring, 2.0))
        p.setBrush(QtGui.QColor("#111a28"))
        p.drawEllipse(QtCore.QPointF(cx, cy), r, r)
        p.setPen(QtGui.QPen(QtGui.QColor("#1f2b3e"), 1.0, DashLine))
        p.setBrush(NoBrush)
        p.drawEllipse(QtCore.QPointF(cx, cy), r * 0.5, r * 0.5)
        p.drawLine(QtCore.QPointF(cx - r, cy), QtCore.QPointF(cx + r, cy))
        p.drawLine(QtCore.QPointF(cx, cy - r), QtCore.QPointF(cx, cy + r))
        # 死区方框
        dz = r * self.DEADZONE
        p.setPen(QtGui.QPen(QtGui.QColor("#334155"), 1.0))
        p.drawRect(QtCore.QRectF(cx - dz, cy - dz, dz * 2, dz * 2))

        p.setPen(QtGui.QColor("#64748b"))
        f = p.font()
        f.setPointSize(8)
        p.setFont(f)
        p.drawText(QtCore.QRectF(cx - 40, cy - r - 2, 80, 14), AlignCenter, "前进 +")
        p.drawText(QtCore.QRectF(cx - 40, cy + r - 12, 80, 14), AlignCenter, "后退 −")
        p.drawText(QtCore.QRectF(cx - r + 2, cy - 16, 40, 14), AlignLeft, "左")
        p.drawText(QtCore.QRectF(cx + r - 22, cy - 16, 20, 14), AlignLeft, "右")

        kx, ky = cx + self._x * r, cy - self._y * r
        vec_col = QtGui.QColor("#fbbf24") if self._external else QtGui.QColor("#38bdf8")
        if not self.live:
            vec_col = QtGui.QColor("#64748b")
        p.setPen(QtGui.QPen(vec_col, 3.0))
        p.drawLine(QtCore.QPointF(cx, cy), QtCore.QPointF(kx, ky))
        p.setPen(QtGui.QPen(QtGui.QColor("#e2e8f0"), 1.5))
        p.setBrush(vec_col)
        p.drawEllipse(QtCore.QPointF(kx, ky), 15, 15)

        t, thr = self.value()
        f.setPointSize(9)
        f.setBold(True)
        p.setFont(f)
        p.setPen(QtGui.QColor("#e2e8f0"))
        txt = f"油门 {thr:+d}  转向 {t:+d}"
        if self.hold:
            txt += "  [HOLD]"
        p.drawText(QtCore.QRectF(0, self.height() - 16, self.width(), 14), AlignCenter, txt)
        if not self.live:
            p.setPen(QtGui.QColor("#f59e0b"))
            p.drawText(QtCore.QRectF(0, 2, self.width(), 14), AlignCenter, "预览：未 Offboard+Armed，不会驱动车轮")


class ChassisCanvas(QtWidgets.QWidget):
    """QPainter 2D 底盘态势图（俯视，车头朝上）。"""

    SONAR_RANGE_MM = 2000.0

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(340, 330)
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
            p.setPen(QtGui.QColor("#64748b"))
            p.drawText(self.rect(), AlignCenter, "等待连接…")
            return

        snap = self._snap
        tel = snap["telemetry"]
        dist = tel["distance_mm"]
        sonar_ang = snap.get("sonar_angle", 90)
        steer_ang = snap.get("steer_angle", 90)
        cx, cy = w * 0.5, h * 0.60  # 车体中心
        body_w, body_h = 72.0, 104.0
        nose_y = cy - body_h * 0.5
        radar_r = min(w * 0.46, nose_y - 26)

        # ---- 1. 告警光晕（避障中 / 障碍）
        if tel["avoiding"] or tel["obstacle"]:
            glow = QtGui.QColor("#f97316" if tel["avoiding"] else "#ef4444")
            glow.setAlpha(55)
            p.setPen(NoPen)
            p.setBrush(glow)
            p.drawRoundedRect(QtCore.QRectF(cx - body_w * 0.5 - 14, cy - body_h * 0.5 - 14,
                                            body_w + 28, body_h + 28), 18, 18)

        # ---- 2. 声呐云台扇区 + 距离环（0..2000mm 线性；350mm 停车环）
        def mm_to_px(mm: float) -> float:
            return radar_r * max(0.0, min(1.0, mm / self.SONAR_RANGE_MM))

        p.setBrush(NoBrush)
        p.setPen(QtGui.QPen(QtGui.QColor("#1e293b"), 1.0, DotLine))
        for mm in (500, 1000, 1500, 2000):
            rr = mm_to_px(mm)
            p.drawArc(QtCore.QRectF(cx - rr, nose_y - rr, rr * 2, rr * 2), 0, 180 * 16)
        rs = mm_to_px(SONAR_STOP_MM)
        p.setPen(QtGui.QPen(QtGui.QColor("#ef4444"), 1.2, DashLine))
        p.drawArc(QtCore.QRectF(cx - rs, nose_y - rs, rs * 2, rs * 2), 0, 180 * 16)

        valid = dist != 0xFFFF
        near = valid and dist < SONAR_STOP_MM
        scol = QtGui.QColor("#ef4444") if near else QtGui.QColor("#34d399")
        # 云台 90° = 正前；角度增大朝左（与 drawPie 的逆时针角一致）
        r_hit = mm_to_px(dist) if valid else radar_r
        fill = QtGui.QColor(scol)
        fill.setAlpha(70 if valid else 25)
        p.setBrush(fill)
        p.setPen(QtGui.QPen(scol, 1.4))
        p.drawPie(QtCore.QRectF(cx - r_hit, nose_y - r_hit, r_hit * 2, r_hit * 2),
                  int((sonar_ang - 15) * 16), int(30 * 16))
        # 中轴线
        rad = math.radians(sonar_ang)
        p.setPen(QtGui.QPen(QtGui.QColor("#475569"), 1.0, DashLine))
        p.drawLine(QtCore.QPointF(cx, nose_y),
                   QtCore.QPointF(cx + radar_r * math.cos(rad), nose_y - radar_r * math.sin(rad)))

        # ---- 3. 车体 + 轮子（前轮按舵机角度偏转）
        p.setBrush(QtGui.QColor("#1e293b"))
        p.setPen(QtGui.QPen(QtGui.QColor("#38bdf8"), 2.0))
        p.drawRoundedRect(QtCore.QRectF(cx - body_w * 0.5, cy - body_h * 0.5, body_w, body_h), 9, 9)

        def draw_wheel(x: float, y: float, ang_deg: float, color: str) -> None:
            p.save()
            p.translate(x, y)
            p.rotate(ang_deg)
            p.setPen(QtGui.QPen(QtGui.QColor("#94a3b8"), 1.0))
            p.setBrush(QtGui.QColor(color))
            p.drawRoundedRect(QtCore.QRectF(-6, -14, 12, 28), 3, 3)
            p.restore()

        steer_dev = -(steer_ang - 90.0)  # 舵机 >90 向左（逆时针），画布 rotate 正为顺时针
        steer_dev = max(-40.0, min(40.0, steer_dev))
        max_cps = max(1000.0, snap["max_pulses"][0] * 20.0)
        sl, sr = tel["speed_l"], tel["speed_r"]

        def spd_col(v: int) -> str:
            if abs(v) < 20:
                return "#334155"
            return "#10b981" if v > 0 else "#f87171"

        fy, ry = cy - body_h * 0.32, cy + body_h * 0.32
        draw_wheel(cx - body_w * 0.5 - 8, fy, steer_dev, "#334155")
        draw_wheel(cx + body_w * 0.5 + 8, fy, steer_dev, "#334155")
        draw_wheel(cx - body_w * 0.5 - 8, ry, 0.0, spd_col(sl))
        draw_wheel(cx + body_w * 0.5 + 8, ry, 0.0, spd_col(sr))

        # ---- 4. 指令矢量（遥测 throttle/turn）
        thr, trn = tel["throttle"], tel["turn"]
        vx, vy = cx + trn * 0.28, cy - thr * 0.36
        p.setPen(QtGui.QPen(QtGui.QColor("#fbbf24"), 2.6))
        p.drawLine(QtCore.QPointF(cx, cy + 6), QtCore.QPointF(vx, vy))
        p.setBrush(QtGui.QColor("#fbbf24"))
        p.drawEllipse(QtCore.QPointF(vx, vy), 3.5, 3.5)

        # ---- 5. 5 路循迹 LED + 加权误差条（-200..200）
        lmask = tel["line_mask"]
        led_y = nose_y + 12
        for i in range(5):
            lx = cx - 28 + i * 14
            on = bool(lmask & (1 << i))
            p.setBrush(QtGui.QColor("#fbbf24") if on else QtGui.QColor("#0f172a"))
            p.setPen(QtGui.QPen(QtGui.QColor("#94a3b8"), 1.0))
            p.drawEllipse(QtCore.QPointF(lx, led_y), 5, 5)
        err = line_error(lmask)
        bar_y = led_y + 11
        p.setPen(QtGui.QPen(QtGui.QColor("#334155"), 1.0))
        p.drawLine(QtCore.QPointF(cx - 30, bar_y), QtCore.QPointF(cx + 30, bar_y))
        if err is not None:
            ex = cx + err / 200.0 * 28
            p.setPen(QtGui.QPen(QtGui.QColor("#fbbf24"), 3.0))
            p.drawLine(QtCore.QPointF(cx, bar_y), QtCore.QPointF(ex, bar_y))

        # ---- 6. 左右红外障碍灯（车头两角）
        ir = tel["ir_mask"]
        for bit, sx in ((1, -1), (2, 1)):
            on = bool(ir & bit)
            p.setBrush(QtGui.QColor("#ef4444") if on else QtGui.QColor("#0f172a"))
            p.setPen(QtGui.QPen(QtGui.QColor("#fca5a5") if on else QtGui.QColor("#475569"), 1.2))
            p.drawEllipse(QtCore.QPointF(cx + sx * (body_w * 0.5 - 6), nose_y + 4), 5, 5)

        # ---- 7. 左右轮速柱（底部两侧）
        bar_h = 70.0
        for side, spd, bx in (("L", sl, 14.0), ("R", sr, w - 34.0)):
            frac = max(-1.0, min(1.0, spd / max_cps))
            base_y = h - 40.0 - bar_h * 0.5
            p.setPen(QtGui.QPen(QtGui.QColor("#1e293b"), 1.0))
            p.setBrush(QtGui.QColor("#0f172a"))
            p.drawRect(QtCore.QRectF(bx, base_y - bar_h * 0.5, 20, bar_h))
            hh = abs(frac) * bar_h * 0.5
            p.setPen(NoPen)
            p.setBrush(QtGui.QColor("#10b981") if frac >= 0 else QtGui.QColor("#f87171"))
            p.drawRect(QtCore.QRectF(bx, base_y - hh if frac >= 0 else base_y, 20, hh))
            p.setPen(QtGui.QColor("#cbd5e1"))
            p.drawText(QtCore.QRectF(bx - 14, base_y + bar_h * 0.5 + 2, 48, 16), AlignCenter, f"{side} {spd}")

        # ---- 8. 偏航罗盘（右上角）
        yaw = tel["yaw_deg"]
        kc = QtCore.QPointF(w - 36, 36)
        p.setPen(QtGui.QPen(QtGui.QColor("#334155"), 1.5))
        p.setBrush(QtGui.QColor("#0f172a"))
        p.drawEllipse(kc, 24, 24)
        yr = math.radians(yaw)
        p.setPen(QtGui.QPen(QtGui.QColor("#a78bfa"), 2.4))
        p.drawLine(kc, QtCore.QPointF(kc.x() - 20 * math.sin(yr), kc.y() - 20 * math.cos(yr)))
        p.setPen(QtGui.QColor("#cbd5e1"))
        p.drawText(QtCore.QRectF(w - 72, 62, 72, 16), AlignCenter, f"{yaw:+.1f}°")

        # ---- 9. 顶部文字
        p.setPen(scol)
        dist_lbl = "无回波" if not valid else f"{dist} mm"
        p.drawText(QtCore.QRectF(8, 6, w - 90, 18), AlignLeft | AlignVCenter,
                   f"声呐 {dist_lbl} · 云台 {sonar_ang}°")
        p.setPen(QtGui.QColor("#94a3b8"))
        p.drawText(QtCore.QRectF(8, 24, w - 90, 18), AlignLeft | AlignVCenter,
                   f"转向舵机 {steer_ang}° ({snap.get('steer_pulse', 1500)}µs)")
        tags = []
        if tel["avoiding"]:
            tags.append("避障中")
        if tel["obstacle"]:
            tags.append("障碍!")
        if tags:
            p.setPen(QtGui.QColor("#fb923c"))
            p.drawText(QtCore.QRectF(0, h - 20, w, 18), AlignCenter, " · ".join(tags))


class ScopeCanvas(QtWidgets.QWidget):
    """超轻量 QPainter 示波器组件（<1ms/帧），支持多通道曲线与水平参考线。"""

    def __init__(self, title: str, y_min: float, y_max: float, ref_y: Optional[float] = None, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(130)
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

        pad_l, pad_r, pad_t, pad_b = 54, 12, 24, 12
        pw, ph = max(10, w - pad_l - pad_r), max(10, h - pad_t - pad_b)
        p.setPen(QtGui.QPen(QtGui.QColor("#1e293b"), 1.0))
        for i in range(5):
            y = pad_t + ph * i / 4.0
            p.drawLine(int(pad_l), int(y), int(w - pad_r), int(y))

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

        p.setPen(QtGui.QColor("#94a3b8"))
        p.drawText(6, pad_t + 8, f"{ymax:.0f}")
        p.drawText(6, int(pad_t + ph), f"{ymin:.0f}")
        p.setPen(QtGui.QColor("#e2e8f0"))
        p.drawText(pad_l, 16, self.title)

        if self.ref_y is not None and ymin <= self.ref_y <= ymax:
            ry = map_y(self.ref_y)
            p.setPen(QtGui.QPen(QtGui.QColor("#ef4444"), 1.2, DashLine))
            p.drawLine(int(pad_l), int(ry), int(w - pad_r), int(ry))

        lx = w - pad_r - 6
        for name, color_hex, arr in reversed(self._series):
            last = next((v for v in reversed(arr) if v is not None and math.isfinite(v)), None)
            label = f"■ {name}" + (f" {last:.0f}" if last is not None else "")
            p.setPen(QtGui.QColor(color_hex))
            lx -= len(label) * 7 + 14
            p.drawText(int(lx), 16, label)

        for _name, color_hex, arr in self._series:
            n = len(arr)
            if n < 2:
                continue
            p.setPen(QtGui.QPen(QtGui.QColor(color_hex), 1.8))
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


# ============================================================================ 主窗口
class VisionCanvas(QtWidgets.QWidget):
    """原生 Qt 视觉叠加渲染画布（零 OpenCV 依赖）：直接绘制树莓派推送的 JPEG + Meta 检测框/死区/误差线/HUD。"""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(420, 280)
        self._pixmap: Optional[QtGui.QPixmap] = None
        self._meta: Optional[Dict] = None
        self._frame_count = 0

    def update_media(self, meta: Optional[Dict], jpeg: bytes) -> None:
        self._meta = meta
        if jpeg:
            img = QtGui.QImage.fromData(jpeg, "JPG")
            if not img.isNull():
                self._pixmap = QtGui.QPixmap.fromImage(img)
                self._frame_count += 1
        self.update()

    def clear_media(self) -> None:
        self._pixmap = None
        self._meta = None
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802 - Qt API
        p = QtGui.QPainter(self)
        p.setRenderHint(Antialiasing, True)
        p.fillRect(self.rect(), QtGui.QColor("#020617"))

        if self._pixmap is None or self._pixmap.isNull():
            p.setPen(QtGui.QColor("#64748b"))
            p.drawText(
                self.rect(),
                AlignCenter,
                "等待树莓派 UDP 视频流...\n顶部端点输入 udp://<树莓派IP>:9000 并点击连接",
            )
            return

        # 等比缩放绘制原始 JPEG
        pm = self._pixmap
        pw, ph = pm.width(), pm.height()
        rw, rh = self.width(), self.height()
        scale = min(rw / max(1, pw), rh / max(1, ph))
        dw, dh = pw * scale, ph * scale
        ox, oy = (rw - dw) / 2.0, (rh - dh) / 2.0
        target_rect = QtCore.QRectF(ox, oy, dw, dh)
        p.drawPixmap(target_rect, pm, QtCore.QRectF(0, 0, pw, ph))

        meta = self._meta or {}
        vis = meta.get("vision") or {}
        fw = max(1, int(vis.get("frame_w") or pw))
        fh = max(1, int(vis.get("frame_h") or ph))
        sx, sy = dw / fw, dh / fh

        # 1. 中心十字与云台死区框
        cx, cy = ox + dw / 2.0, oy + dh / 2.0
        dz_w = float(vis.get("deadzone") or 0.08) * dw / 2.0
        dz_h = float(vis.get("vert_deadzone") or 0.08) * dh / 2.0
        p.setPen(QtGui.QPen(QtGui.QColor("#eab308"), 1, DashLine))
        p.setBrush(NoBrush)
        p.drawRect(QtCore.QRectF(cx - dz_w, cy - dz_h, dz_w * 2, dz_h * 2))
        p.setPen(QtGui.QPen(QtGui.QColor("#e2e8f0"), 1))
        p.drawLine(QtCore.QPointF(cx - 12, cy), QtCore.QPointF(cx + 12, cy))
        p.drawLine(QtCore.QPointF(cx, cy - 12), QtCore.QPointF(cx, cy + 12))

        # 2. 候选框
        sel_idx = int(vis.get("selected_index", -1))
        for i, b in enumerate(vis.get("boxes") or []):
            if vis.get("has_selected") and i == sel_idx:
                continue
            r = QtCore.QRectF(ox + b["x"] * sx, oy + b["y"] * sy, b["w"] * sx, b["h"] * sy)
            p.setPen(QtGui.QPen(QtGui.QColor("#38bdf8"), 1))
            p.drawRect(r)

        # 3. 选中目标（原始框 + 滤波框 + 中心误差向量）
        if vis.get("has_selected"):
            rb = vis.get("raw_box") or {}
            if rb.get("w", 0) > 0 and rb.get("h", 0) > 0:
                p.setPen(QtGui.QPen(QtGui.QColor("#93c5fd"), 1, DotLine))
                p.drawRect(QtCore.QRectF(ox + rb["x"] * sx, oy + rb["y"] * sy, rb["w"] * sx, rb["h"] * sy))
            sb = vis.get("selected_box") or {}
            if sb.get("w", 0) > 0 and sb.get("h", 0) > 0:
                col = "#ef4444" if vis.get("state") == "VETO" else ("#f59e0b" if vis.get("track_locked") else "#22c55e")
                p.setPen(QtGui.QPen(QtGui.QColor(col), 2.5))
                p.drawRect(QtCore.QRectF(ox + sb["x"] * sx, oy + sb["y"] * sy, sb["w"] * sx, sb["h"] * sy))
                tx = ox + (sb["x"] + sb["w"] / 2.0) * sx
                ty = oy + (sb["y"] + sb["h"] / 2.0) * sy
                p.setPen(QtGui.QPen(QtGui.QColor("#f472b6"), 1.8))
                p.drawLine(QtCore.QPointF(cx, cy), QtCore.QPointF(tx, ty))
                p.setBrush(QtGui.QColor(col))
                p.drawEllipse(QtCore.QPointF(tx, ty), 4, 4)

        # 4. 顶部半透明 HUD 条
        hud_rect = QtCore.QRectF(ox, oy, dw, 24)
        p.fillRect(hud_rect, QtGui.QColor(15, 23, 42, 195))
        p.setPen(QtGui.QColor("#f8fafc"))
        hud_text = (
            f" Owner:{meta.get('owner', '--')} | {vis.get('detector', '--')}/{vis.get('track_mode', '--')} "
            f"[{vis.get('state', '--')}] | FPS:{vis.get('fps', 0):.1f} Infer:{vis.get('infer_ms', 0):.1f}ms | "
            f"P:{vis.get('target_pitch', 90)}° Y:{vis.get('target_yaw', 90)}° "
            f"Thr:{vis.get('target_throttle', 0)} Trn:{vis.get('target_turn', 0)}"
        )
        p.drawText(hud_rect, AlignLeft | AlignVCenter, hud_text)


class QtGroundStationWindow(QtWidgets.QMainWindow):
    def __init__(self, gs: GroundStation, initial_port: str = "", initial_baud: int = 115200) -> None:
        super().__init__()
        self.gs = gs
        self.setWindowTitle(f"TinyGo STM32 上位机 · {QT_BINDING}")
        self.resize(1440, 900)
        self.setStyleSheet(DARK_QSS)

        self._pending: Dict[str, Callable[[], None]] = {}  # 60ms 合并节流队列
        self._keys: set = set()
        self._last_log_seq = -1
        self._last_log_filter = ""
        self._last_media_seq = 0
        self._agent_synced_once = False
        self._last_mode_id = -1
        self._last_level_synced: Optional[int] = None
        self._scope_paused = False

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
    def _set_checked_silent(w, checked: bool) -> None:
        if w.isChecked() != checked:
            w.blockSignals(True)
            w.setChecked(checked)
            w.blockSignals(False)

    @staticmethod
    def _set_value_silent(w, value: int) -> None:
        if w.value() != value:
            w.blockSignals(True)
            w.setValue(value)
            w.blockSignals(False)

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

        btn_ref = QtWidgets.QPushButton("刷新")
        btn_ref.clicked.connect(lambda: self._refresh_ports(self.cmb_port.currentText()))
        self.btn_conn = QtWidgets.QPushButton("连接")
        self.btn_conn.setObjectName("btnPrimary")
        self.btn_conn.clicked.connect(self._on_connect_serial)
        btn_demo = QtWidgets.QPushButton("Demo 仿真")
        btn_demo.clicked.connect(lambda: self._safe(self.gs.connect_demo))
        btn_disc = QtWidgets.QPushButton("断开")
        btn_disc.clicked.connect(self._on_disconnect)

        btn_link = QtWidgets.QPushButton("Offboard + Arm")
        btn_link.setObjectName("btnPrimary")
        btn_link.setToolTip("SetMode(Offboard) → SetReady(1) → 开启 150ms SetDrive 保活")
        btn_link.clicked.connect(lambda: self._safe(self.gs.enter_link_and_arm))
        btn_arm = QtWidgets.QPushButton("ARM")
        btn_arm.setObjectName("btnArm")
        btn_arm.setToolTip("System.SetReady(1)：固件仅在 Offboard 模式下接受")
        btn_arm.clicked.connect(lambda: self._safe(lambda: self.gs.set_ready(True)))
        btn_disarm = QtWidgets.QPushButton("DISARM")
        btn_disarm.setToolTip("System.SetReady(0)：解除武装（解除后允许调参）")
        btn_disarm.clicked.connect(lambda: self._safe(lambda: self.gs.set_ready(False)))
        btn_stop = QtWidgets.QPushButton("急停 STOP  (Space)")
        btn_stop.setObjectName("btnStop")
        btn_stop.setFocusPolicy(NoFocus)
        btn_stop.clicked.connect(self._on_stop)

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

    def _safe(self, fn: Callable[[], None]) -> None:
        try:
            fn()
        except Exception as exc:  # noqa: BLE001 - GUI 层统一兜底
            self.gs.log("ERR", str(exc))

    # ------------------------------------------------------------------ 驾驶
    def _scaled(self, turn: int, throttle: int) -> Tuple[int, int]:
        k = self.sp_scale.value() / 100.0
        return int(round(turn * k)), int(round(throttle * k))

    def _apply_drive(self, turn: int, throttle: int, immediate: bool = False) -> None:
        self.lbl_out.setText(f"下发：油门 {throttle:+d} / 转向 {turn:+d}")
        if immediate:
            self._pending.pop("drive", None)
            self._safe(lambda: self.gs.set_drive_target(throttle, turn))
        else:
            self._queue("drive", lambda: self.gs.set_drive_target(throttle, turn))

    def _on_pad_change(self, turn: int, throttle: int, released: bool) -> None:
        t, thr = self._scaled(turn, throttle)
        self._apply_drive(t, thr, immediate=released or (t == 0 and thr == 0))

    def _on_hold_toggled(self, on: bool) -> None:
        self.pad.hold = bool(on)
        if not on:
            self.pad.recenter(notify=True)

    def _set_drive_page(self, idx: int) -> None:
        """切换 Drive / Wheel：两种命令互斥，切换时先把另一种归零。"""
        self.stack_drive.setCurrentIndex(idx)
        self._clear_keys()
        if idx == 0:
            self._zero_wheels(send=True)
            self.pad.recenter(notify=False)
            self._apply_drive(0, 0, immediate=True)
        else:
            self.pad.recenter(notify=False)
            self._zero_wheels(send=True)

    def _queue_wheel(self) -> None:
        l, r = self.sp_wl.value(), self.sp_wr.value()
        self._queue("wheel", lambda: self.gs.set_wheel_target(l, r))

    def _zero_wheels(self, send: bool = True) -> None:
        for w in (self.sp_wl, self.sp_wr):
            self._set_value_silent(w, 0)
        for w in (self.sl_wl, self.sl_wr):
            self._set_value_silent(w, 0)
        if send:
            self._pending.pop("wheel", None)
            self._safe(lambda: self.gs.set_wheel_target(0, 0))

    def _keyboard_vector(self) -> Tuple[int, int]:
        mag = self.sp_kb.value()
        thr = (mag if "fwd" in self._keys else 0) - (mag if "back" in self._keys else 0)
        trn = (mag if "right" in self._keys else 0) - (mag if "left" in self._keys else 0)
        return trn, thr

    def _apply_keyboard(self) -> None:
        trn, thr = self._keyboard_vector()
        self.pad.set_external(trn, thr)
        self._apply_drive(trn, thr, immediate=(trn == 0 and thr == 0))

    def _clear_keys(self) -> None:
        if self._keys:
            self._keys.clear()
            self.pad.set_external(0, 0)
            if self.stack_drive.currentIndex() == 0:
                self._apply_drive(0, 0, immediate=True)

    def _keyboard_drive_active(self) -> bool:
        return (self.chk_kb.isChecked() and self.tabs.currentIndex() == 0
                and self.stack_drive.currentIndex() == 0)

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
        if action is None or not self._keyboard_drive_active():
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
            self._safe(lambda: self.gs.connect_serial(port, baud))

    def _on_disconnect(self) -> None:
        self._reset_drive_ui()
        self._last_media_seq = 0
        self._agent_synced_once = False
        self.vision_canvas.clear_media()
        self._safe(self.gs.disconnect)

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
        self._safe(self.gs.emergency_stop)

    def _on_center_steering(self) -> None:
        self._pending.pop("steer", None)
        self._set_value_silent(self.sp_str, 90)
        self._set_value_silent(self.sl_str, 90)
        self._set_value_silent(self.sp_pulse, 1500)
        self._safe(self.gs.center_steering)

    def _on_ping_sync(self) -> None:
        def _do() -> None:
            self.gs.ping()
            self.gs.request_status()
        self._safe(_do)

    def _on_apply_autotune(self) -> None:
        def _do() -> None:
            if not self.gs.apply_autotune_to_firmware():
                self.gs.log("WARN", "尚无 Auto-Tune 结果，请先运行一键整定")
                return
            snap = self.gs.snapshot()
            for sp, v in zip((self.sp_skp, self.sp_ski, self.sp_skd), snap["speed_pid"]):
                sp.setValue(int(v))
            self.sp_mpl.setValue(int(snap["max_pulses"][0]))
            self.sp_mpr.setValue(int(snap["max_pulses"][1]))
        self._safe(_do)

    def _on_export_go(self) -> None:
        code = self.gs.build_go_config_snippet()
        out = Path(__file__).resolve().parent / "exported_config.go.txt"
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
        out = Path(__file__).resolve().parent / "telemetry_export.csv"
        try:
            n = self.gs.export_csv(str(out))
            self.gs.log("SYS", f"已保存 {n} 行遥测 -> {out}")
        except OSError as exc:
            self.gs.log("ERR", f"导出 CSV 失败: {exc}")

    def _on_clear_logs(self) -> None:
        self.gs.clear_logs()
        self.txt_log.clear()

    # ------------------------------------------------------------------ 周期刷新
    def _set_pill(self, key: str, text: str, style: str) -> None:
        lb = self.pill[key]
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
            self._set_pill("tel", "未连接", PILL_OFF)
        elif age is not None and age < 1.0:
            self._set_pill("tel", f"{conn_tag} · 遥测 {age * 1000:.0f}ms", PILL_OK)
        elif age is not None:
            self._set_pill("tel", f"{conn_tag} · 遥测中断 {age:.1f}s", PILL_BAD)
        else:
            self._set_pill("tel", f"{conn_tag} · 等待遥测…", PILL_WARN)

        live = snap["connected"] and age is not None and age < 1.5
        mode_id = tel["mode"]
        self._set_pill("mode", f"模式 {tel['mode_name']}",
                       pill_style(MODE_COLORS.get(mode_id, "#334155")) if live else PILL_OFF)
        self._set_pill("arm", "ARMED" if tel["armed"] else "DISARMED",
                       pill_style("#15803d", "#ffffff", "#22c55e") if tel["armed"] else PILL_OFF)
        fs_label = f"FS:{tel.get('failsafe_reason_name', 'ON')}" if (tel["failsafe"] and tel.get("has_ext") and tel.get("failsafe_reason", 0) != 0) else ("FAILSAFE!" if tel["failsafe"] else "FAILSAFE")
        self._set_pill("fs", fs_label, PILL_BAD if tel["failsafe"] else PILL_OFF)
        self._set_pill("avoid", "避障中" if tel["avoiding"] else "AVOID", PILL_WARN if tel["avoiding"] else PILL_OFF)
        self._set_pill("obs", "障碍!" if tel["obstacle"] else "OBSTACLE", PILL_BAD if tel["obstacle"] else PILL_OFF)
        self._set_pill("link", "LINK", PILL_OK if tel["link_ok"] else PILL_OFF)
        self._set_pill("ps2", "PS2 在线" if tel["ps2_ok"] else "PS2 离线", PILL_OK if tel["ps2_ok"] else PILL_OFF)
        self._set_pill("imu", "IMU OK" if tel["imu_ok"] else "IMU OFF", PILL_OK if tel["imu_ok"] else PILL_OFF)
        self._set_pill("cl", "闭环 ON" if snap["closed_loop"] else "闭环 OFF", PILL_INFO if snap["closed_loop"] else PILL_OFF)
        self._set_pill("drv", "UART 驾驶 ON" if snap["uart_drive"] else "UART 驾驶 OFF",
                       PILL_OK if snap["uart_drive"] else PILL_OFF)
        self.lbl_stats.setText(f"TX:{st['tx']}  RX:{st['rx']}  TEL:{tel_cnt}  ERR:{st['err']}")

        # ---- 权限横幅
        level, text, drive_ok, tune_ok = permission_state(snap)
        style = BANNER_STYLES[level]
        for bn in (self.banner_drive, self.banner_tune):
            if bn.text() != text:
                bn.setText(text)
            if bn.styleSheet() != style:
                bn.setStyleSheet(style)
        if self.pad.live != drive_ok:
            self.pad.live = drive_ok
            self.pad.update()

        # ---- 模式按钮高亮
        if mode_id != self._last_mode_id:
            self._last_mode_id = mode_id
            for mid, btn in self._mode_btns.items():
                if mid == mode_id:
                    c = MODE_COLORS[mid]
                    btn.setStyleSheet(f"background-color: {c}; color: #ffffff; border: 2px solid #e2e8f0; font-weight: 700;")
                else:
                    btn.setStyleSheet("")

        # ---- 后端状态回写（不触发 TX）
        lvl = int(snap["level"])
        if lvl != self._last_level_synced:
            self._last_level_synced = lvl
            if not self.sl_lvl.isSliderDown() and not self.sp_lvl.hasFocus() and "level" not in self._pending:
                self._set_value_silent(self.sp_lvl, lvl)
                self._set_value_silent(self.sl_lvl, lvl)
        for chk in (self.chk_cl, self.chk_cl2):
            self._set_checked_silent(chk, bool(snap["closed_loop"]))
        self._set_checked_silent(self.chk_tel, bool(snap.get("telemetry_enabled", True)))
        if not self.sp_pulse.hasFocus():
            self._set_value_silent(self.sp_pulse, int(snap.get("steer_pulse", 1500)))
        steer = int(snap.get("steer_angle", 90))
        if not self.sl_str.isSliderDown() and not self.sp_str.hasFocus() and "steer" not in self._pending:
            self._set_value_silent(self.sp_str, steer)
            self._set_value_silent(self.sl_str, steer)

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
        if snap.get("is_udp"):
            ag = snap.get("agent") or {}
            owner = ag.get("owner", "--")
            has_vis = ag.get("has_vision", False)
            tmode = ag.get("track_mode", "--")
            self.lbl_agent.setStyleSheet(BANNER_STYLES["ok"] if owner == "vision" else BANNER_STYLES["warn"])
            self.lbl_agent.setText(
                f"树莓派中枢已连接（{snap['port']}） · 当前控制权: {owner} · 视觉插件: {'启用 (' + tmode + ')' if has_vis else '纯中继'}"
            )
            if ag and not self._agent_synced_once:
                self._agent_synced_once = True
                if tmode in ("gimbal", "cascade", "chassis"):
                    self.cmb_tmode.setCurrentText(tmode)
                if ag.get("yaw_kp") is not None:
                    self.sp_ykp.setValue(float(ag["yaw_kp"]))
                if ag.get("yaw_kd") is not None:
                    self.sp_ykd.setValue(float(ag["yaw_kd"]))
                if ag.get("pitch_kp") is not None:
                    self.sp_pkp.setValue(float(ag["pitch_kp"]))
                if ag.get("pitch_kd") is not None:
                    self.sp_pkd.setValue(float(ag["pitch_kd"]))
            mseq, mmeta, mjpeg = self.gs.latest_media()
            if mseq != self._last_media_seq:
                self._last_media_seq = mseq
                self.vision_canvas.update_media(mmeta, mjpeg)
        else:
            self.lbl_agent.setStyleSheet(BANNER_STYLES["off"])
            self.lbl_agent.setText("未通过 udp:// 连接树莓派 car-agent（直连串口时可在本页下方直测二维云台）")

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
