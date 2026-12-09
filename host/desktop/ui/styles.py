"""host/desktop/ui/styles.py — 样式常量、QSS 主题与权限/循迹状态推导。"""

from __future__ import annotations

from typing import Optional, Tuple

MODE_LABELS = {0: "RC 遥控", 1: "AutoLine 循迹", 2: "AutoAvoid 避障", 3: "Offboard 外部"}
MODE_COLORS = {0: "#1d4ed8", 1: "#7c3aed", 2: "#b45309", 3: "#0f766e"}
LINE_WEIGHTS = (-200, -100, 0, 100, 200)  # 与 firmware/control/line.go lineWeights 一致
SONAR_STOP_MM = 350                       # 与 firmware/control/link.go / AutoAvoid 避障阈值一致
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

