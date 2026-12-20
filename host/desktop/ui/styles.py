"""host/desktop/ui/styles.py — 样式常量、QSS 主题与权限/循迹状态推导。"""

from __future__ import annotations

import math
from typing import Iterable, List, Optional, Tuple

MODE_LABELS = {0: "RC 遥控", 1: "AutoLine 循迹", 2: "AutoAvoid 避障", 3: "Offboard 外部"}
MODE_COLORS = {0: "#1d4ed8", 1: "#7c3aed", 2: "#b45309", 3: "#0f766e"}
VISION_MODE_COLORS = {"stream": "#0284c7", "detect": "#d97706", "track": "#16a34a"}
MONO_FONT = "monospace"
LINE_WEIGHTS = (-200, -100, 0, 100, 200)  # 与 firmware/control/line.go lineWeights 一致
SONAR_STOP_MM = 350                       # 与 firmware/control/link.go / AutoAvoid 避障阈值一致
SEND_COALESCE_MS = 60                     # 滑条/摇杆写入合并节流周期
LOG_TAGS = ("ALL", "TX", "RX", "ERR", "WARN", "TUNE", "SYS", "RAW")
DEFAULT_UDP_PRESETS = ("udp://127.0.0.1:9000",)

# 与 vision/follow/cmd/preview/overlay.go 保持一致的 5 点人脸配色与 COCO-17 骨架拓扑
FACE_KP_COLORS = ("#3cf0ff", "#3cf0ff", "#ffe63c", "#ff825a", "#ff825a")
COCO17_EDGES = (
    (0, 1), (0, 2), (1, 3), (2, 4),          # 头部五官
    (5, 6), (5, 7), (7, 9), (6, 8), (8, 10), # 双肩与双臂
    (5, 11), (6, 12), (11, 12),              # 躯干
    (11, 13), (13, 15), (12, 14), (14, 16),  # 双腿
)


DARK_QSS = """
QMainWindow, QDialog { background-color: #0d1117; }
QWidget { color: #e6edf3; font-size: 13px; }
QAbstractItemView { background-color: #0b1018; color: #e6edf3; selection-background-color: #1d4ed8; }
QToolTip { background-color: #1e293b; color: #e6edf3; border: 1px solid #334155; padding: 4px; }
QGroupBox {
    background-color: #141b26; border: 1px solid #243043; border-radius: 8px;
    margin-top: 10px; padding: 10px 8px 8px 8px; font-weight: 600; color: #38bdf8;
}
QGroupBox:disabled { color: #64748b; border-color: #1e293b; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
QTabWidget::pane { border: 1px solid #243043; border-radius: 8px; background-color: #111824; top: -1px; }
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
QPushButton#btnArm { background-color: #15803d; border-color: #22c55e; font-weight: 700; }
QPushButton#btnArm:hover { background-color: #16a34a; }
QPushButton#btnTeal { background-color: #0f766e; border-color: #14b8a6; font-weight: 600; }
QPushButton#btnTeal:hover { background-color: #0d9488; }
QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {
    background-color: #0b1018; color: #f8fafc; border: 1px solid #334155;
    border-radius: 6px; padding: 3px 7px;
}
QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {
    background-color: #0f172a; color: #475569; border-color: #1e293b;
}
QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #38bdf8; }
QCheckBox { spacing: 6px; }
QCheckBox:disabled { color: #475569; }
QSlider::groove:horizontal { height: 6px; background: #1e293b; border-radius: 3px; }
QSlider::handle:horizontal { background: #38bdf8; width: 15px; margin: -5px 0; border-radius: 7px; }
QSlider::handle:horizontal:disabled { background: #475569; }
QSlider::sub-page:horizontal { background: #1d4ed8; border-radius: 3px; }
QSlider::sub-page:horizontal:disabled { background: #334155; }
QScrollArea { background: transparent; border: none; }
QScrollBar:vertical { background: #0b1018; width: 8px; margin: 0; border-radius: 4px; }
QScrollBar::handle:vertical { background: #334155; min-height: 24px; border-radius: 4px; }
QScrollBar::handle:vertical:hover { background: #475569; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }
QScrollBar:horizontal { background: #0b1018; height: 8px; margin: 0; border-radius: 4px; }
QScrollBar::handle:horizontal { background: #334155; min-width: 24px; border-radius: 4px; }
QScrollBar::handle:horizontal:hover { background: #475569; }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0px; }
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
CARD_VAL_STYLE = "font-size: 15px; font-weight: 700; font-family: monospace; background: transparent; "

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


def vision_ui_state(snap: dict) -> dict:
    """从地面站快照推导 UDP 树莓派视觉与控制权 UI 状态（零 Qt 依赖）。"""
    connected = bool(snap.get("connected", True))
    is_udp = connected and bool(snap.get("is_udp"))
    ag = (snap.get("agent") or {}) if is_udp else {}
    has_vision = bool(ag.get("has_vision", False))
    has_detector = bool(ag.get("has_detector", False))
    owner = str(ag.get("owner") or "").strip().lower()
    track_mode = str(ag.get("track_mode") or "").strip()
    vmode = str(ag.get("vision_mode") or "").strip().lower()
    if is_udp and has_vision and not vmode:
        vmode = "track" if owner == "vision" else ("detect" if has_detector else "stream")
    vision_owned = bool(is_udp and (owner == "vision" or vmode == "track"))
    return {
        "is_udp": is_udp,
        "has_vision": has_vision,
        "has_detector": has_detector,
        "owner": owner or "--",
        "track_mode": track_mode or "--",
        "vision_mode": vmode,
        "vision_owned": vision_owned,
        "can_stream": bool(is_udp and has_vision),
        "can_detect": bool(is_udp and has_vision and has_detector),
    }


def permission_state(snap: dict) -> Tuple[str, str, bool, bool]:
    """按固件 control.HostAllows 与树莓派控制权规则推导当前权限。

    返回 (level, text, drive_ok, tune_ok)：
      PERM_DRIVE：mode==Offboard 且 armed 且非 OwnerVision（否则 SetDrive/SetWheel 被拒或被视觉接管）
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
    if vision_ui_state(snap)["vision_owned"]:
        return (
            "info",
            "视觉追踪接管中 (Owner: VISION · TRACK)：PC 底盘与云台直控已锁定，Space 急停随时有效。",
            False,
            True,
        )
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


def build_port_options(
    serial_ports: Iterable[str],
    prefer: str = "",
    last_port: str = "",
) -> Tuple[List[str], str]:
    """合并物理串口、常用 UDP 预置、上次记忆地址与当前输入，去重保序并返回 (候选列表, 默认选中项)。"""
    prefer_s = str(prefer or "").strip()
    last_s = str(last_port or "").strip()
    options: List[str] = []
    seen = set()

    def _add(item: str) -> None:
        s = str(item or "").strip()
        if s and s not in seen:
            seen.add(s)
            options.append(s)

    for p in serial_ports:
        _add(p)
    if last_s:
        _add(last_s)
    for preset in DEFAULT_UDP_PRESETS:
        _add(preset)
    if prefer_s:
        _add(prefer_s)

    selected = prefer_s or last_s or (options[0] if options else "")
    return options, selected


def _finite_number(val) -> Optional[float]:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return None
    f = float(val)
    return f if math.isfinite(f) else None


def filter_keypoints(
    raw_kps,
    frame_w: float,
    frame_h: float,
) -> Tuple[str, List[Optional[Tuple[float, float, float]]]]:
    """校验并过滤 5 点人脸 / 17 点 COCO 骨架关键点，保索引返回 (kind, [(x, y, conf) | None, ...])。

    任一点若非有限数、越出 [0, frame_w]x[0, frame_h] 或低于置信度阈值，则置为 None（不裁边防飞线）。
    """
    if not isinstance(raw_kps, (list, tuple)):
        return "", []
    n = len(raw_kps)
    if n == 5:
        kind, min_conf = "face5", 1e-6
    elif n == 17:
        kind, min_conf = "coco17", 0.30
    else:
        return "", []

    fw = _finite_number(frame_w)
    fh = _finite_number(frame_h)
    if fw is None or fh is None or fw <= 0.0 or fh <= 0.0:
        return "", []

    pts: List[Optional[Tuple[float, float, float]]] = []
    for kp in raw_kps:
        if not isinstance(kp, (list, tuple)) or len(kp) < 3:
            pts.append(None)
            continue
        x = _finite_number(kp[0])
        y = _finite_number(kp[1])
        c = _finite_number(kp[2])
        if (
            x is None or y is None or c is None
            or x < 0.0 or x > fw or y < 0.0 or y > fh
            or c < min_conf
        ):
            pts.append(None)
            continue
        pts.append((x, y, c))
    return kind, pts

