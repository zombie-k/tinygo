"""host/desktop/ui/theme.py — 零 Qt 依赖的深色主题 QSS、徽章配色与静态视觉常量（纯常量模块，任意线程只读）。"""
from __future__ import annotations

MODE_LABELS = {0: "RC 遥控", 1: "AutoLine 循迹", 2: "AutoAvoid 避障", 3: "Offboard 外部"}
MODE_COLORS = {0: "#1d4ed8", 1: "#7c3aed", 2: "#b45309", 3: "#0f766e"}
VISION_MODE_COLORS = {"stream": "#0284c7", "detect": "#d97706", "track": "#16a34a"}
MONO_FONT = "monospace"
SEND_COALESCE_MS = 60
LOG_TAGS = ("ALL", "TX", "RX", "ERR", "WARN", "TUNE", "SYS", "RAW")

# 与 vision/follow/cmd/preview/overlay.go 对齐的 5 点人脸配色与 COCO-17 骨架边表
FACE_KP_COLORS = ("#3cf0ff", "#3cf0ff", "#ffe63c", "#ff825a", "#ff825a")
COCO17_EDGES = (
    (0, 1), (0, 2), (1, 3), (2, 4),
    (5, 6), (5, 7), (7, 9), (6, 8), (8, 10),
    (5, 11), (6, 12), (11, 12),
    (11, 13), (13, 15), (12, 14), (14, 16),
)

DARK_QSS = """
QMainWindow, QDialog { background-color: #0d1117; }
QWidget { color: #e6edf3; font-size: 13px; }
QAbstractItemView { background-color: #0b1018; color: #e6edf3; selection-background-color: #1d4ed8; }
QToolTip { background-color: #1e293b; color: #e6edf3; border: 1px solid #334155; padding: 4px; }
QGroupBox {
    background-color: #141b26; border: 1px solid #243043; border-radius: 8px;
    margin-top: 14px; padding: 16px 8px 8px 8px; font-weight: 600; color: #93c5fd;
}
QGroupBox:disabled { color: #64748b; border-color: #1e293b; }
QGroupBox::title {
    subcontrol-origin: margin; subcontrol-position: top left;
    left: 12px; top: 2px; padding: 1px 8px;
    color: #93c5fd; background-color: #141b26; border-radius: 4px;
}
QGroupBox::title:disabled { color: #64748b; }
QTabWidget::pane { border: 1px solid #243043; border-radius: 8px; background-color: #0d1117; top: -1px; }
QTabBar::tab {
    background-color: #161f2e; color: #94a3b8; border: 1px solid #243043;
    border-bottom: none; border-top-left-radius: 7px; border-top-right-radius: 7px;
    padding: 6px 14px; margin-right: 4px; font-weight: 600;
}
QTabBar::tab:selected { background-color: #1d4ed8; color: #ffffff; border-color: #3b82f6; }
QTabBar::tab:hover:!selected { background-color: #1f2b3e; color: #e6edf3; }
QPushButton {
    background-color: #1f2937; color: #f8fafc; border: 1px solid #334155;
    border-radius: 6px; padding: 5px 10px; font-weight: 500;
}
QPushButton:hover { border-color: #38bdf8; background-color: #273549; }
QPushButton:pressed { background-color: #0f172a; }
QPushButton:checked { background-color: #1d4ed8; border-color: #60a5fa; color: #ffffff; font-weight: 700; }
QPushButton:disabled { color: #475569; border-color: #1e293b; background-color: #131a24; }
QPushButton#btnStop { background-color: #b91c1c; border-color: #ef4444; font-weight: 800; padding: 6px 16px; }
QPushButton#btnStop:hover { background-color: #dc2626; }
QPushButton#btnPrimary { background-color: #1d4ed8; border-color: #3b82f6; font-weight: 600; }
QPushButton#btnPrimary:hover { background-color: #2563eb; }
QPushButton#btnTeal { background-color: #0f766e; border-color: #14b8a6; font-weight: 600; }
QPushButton#btnTeal:hover { background-color: #0d9488; }
QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit, QLineEdit {
    background-color: #0b1018; color: #f8fafc; border: 1px solid #334155;
    border-radius: 6px; padding: 3px 7px;
}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #38bdf8; }
QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {
    background-color: #0f172a; color: #475569; border-color: #1e293b;
}
QCheckBox { color: #e6edf3; spacing: 6px; background: transparent; }
QCheckBox:disabled { color: #74869e; }
QCheckBox::indicator {
    width: 15px; height: 15px; border-radius: 3px;
    border: 1.5px solid #64748b; background-color: #0b1018;
}
QCheckBox::indicator:hover { border-color: #38bdf8; }
QCheckBox::indicator:checked { background-color: #2563eb; border: 1.5px solid #60a5fa; }
QCheckBox::indicator:disabled { background-color: #131a24; border-color: #334155; }
QCheckBox::indicator:checked:disabled { background-color: #1e3a8a; border-color: #334155; }
QSlider::groove:horizontal { height: 6px; background: #1e293b; border-radius: 3px; }
QSlider::handle:horizontal { background: #38bdf8; width: 15px; margin: -5px 0; border-radius: 7px; }
QSlider::handle:horizontal:disabled { background: #475569; }
QSlider::sub-page:horizontal { background: #1d4ed8; border-radius: 3px; }
QSlider::sub-page:horizontal:disabled { background: #334155; }
QScrollArea { background-color: #0d1117; border: none; }
QScrollArea > QWidget > QWidget, QWidget#qt_scrollarea_viewport, #scrollContent { background-color: #0d1117; }
QFrame#metricCard { background-color: #0b1018; border: 1px solid #223045; border-radius: 7px; }
QFrame#lockBar { background-color: #0c1f3f; border: 1px solid #3b82f6; border-radius: 6px; }
QLabel#banner { border-radius: 7px; padding: 6px 10px; font-weight: 600; }
QLabel#hint { color: #94a3b8; font-size: 12px; }
QSplitter::handle { background-color: #1e293b; }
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
PILL_AK = pill_style("#0e7490", "#ecfeff", "#22d3ee")
PILL_AR = pill_style("#78350f", "#fef3c7", "#f59e0b")
PILL_FIXED_AR = pill_style("#1e293b", "#cbd5e1", "#475569")

CAP_BADGE_ON = (
    "background-color: #0c4a6e; color: #bae6fd; border: 1px solid #0284c7; "
    "border-radius: 4px; padding: 1px 5px; font-size: 11px; font-weight: 600;"
)
CAP_BADGE_OFF = (
    "background-color: #0f172a; color: #475569; border: 1px solid #1e293b; "
    "border-radius: 4px; padding: 1px 5px; font-size: 11px;"
)
CARD_VAL_STYLE = "font-size: 15px; font-weight: 700; font-family: monospace; background: transparent; "

BANNER_STYLES = {
    "ok": "background-color: #052e1f; color: #6ee7b7; border: 1px solid #10b981;",
    "warn": "background-color: #3b2405; color: #fcd34d; border: 1px solid #f59e0b;",
    "bad": "background-color: #3f0d0d; color: #fca5a5; border: 1px solid #ef4444;",
    "info": "background-color: #0c1f3f; color: #93c5fd; border: 1px solid #3b82f6;",
    "off": "background-color: #111827; color: #94a3b8; border: 1px solid #334155;",
}
