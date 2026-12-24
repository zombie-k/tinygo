"""host/desktop/ui — PySide6/PyQt5 兼容层与界面组件包。"""

from __future__ import annotations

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
Vertical = _qenum(Qt, "Vertical", "Orientation")
LeftButton = _qenum(Qt, "LeftButton", "MouseButton")
DashLine = _qenum(Qt, "DashLine", "PenStyle")
DotLine = _qenum(Qt, "DotLine", "PenStyle")
NoPen = _qenum(Qt, "NoPen", "PenStyle")
NoBrush = _qenum(Qt, "NoBrush", "BrushStyle")
NoFocus = _qenum(Qt, "NoFocus", "FocusPolicy")
ClickFocus = _qenum(Qt, "ClickFocus", "FocusPolicy")
NoModifier = _qenum(Qt, "NoModifier", "KeyboardModifier")
Antialiasing = _qenum(QtGui.QPainter, "Antialiasing", "RenderHint")
EV_KEY_PRESS = _qenum(QtCore.QEvent, "KeyPress", "Type")
EV_KEY_RELEASE = _qenum(QtCore.QEvent, "KeyRelease", "Type")
EV_WINDOW_DEACTIVATE = _qenum(QtCore.QEvent, "WindowDeactivate", "Type")

KEY = {name: _qenum(Qt, name, "Key") for name in (
    "Key_Space", "Key_Escape", "Key_V", "Key_W", "Key_A", "Key_S", "Key_D", "Key_Up", "Key_Down", "Key_Left", "Key_Right",
)}
DRIVE_KEYS = {
    KEY["Key_W"]: "fwd", KEY["Key_Up"]: "fwd",
    KEY["Key_S"]: "back", KEY["Key_Down"]: "back",
    KEY["Key_A"]: "left", KEY["Key_Left"]: "left",
    KEY["Key_D"]: "right", KEY["Key_Right"]: "right",
}
