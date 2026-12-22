"""host/desktop/ui/styles.py — 样式常量、QSS 主题与权限/循迹状态推导。"""

from __future__ import annotations

import math
from typing import Iterable, List, Optional, Tuple

try:
    import protocol_gen as _pgen
except ImportError:
    from .. import protocol_gen as _pgen

CAP_BADGES = (
    ("steer_servo", _pgen.CAP_STEER_SERVO, "ch0舵机"),
    ("gimbal", _pgen.CAP_GIMBAL, "云台"),
    ("imu", _pgen.CAP_IMU, "IMU"),
    ("encoders", _pgen.CAP_ENCODERS, "编码器"),
    ("line", _pgen.CAP_LINE, "循迹"),
    ("ir", _pgen.CAP_IR, "红外"),
    ("sonar_servo", _pgen.CAP_SONAR_SERVO, "声呐"),
    ("auto_avoid", _pgen.CAP_AUTO_AVOID, "避障"),
)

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
QCheckBox { color: #e6edf3; spacing: 6px; background: transparent; }
QCheckBox:disabled { color: #74869e; }
QCheckBox::indicator {
    width: 15px; height: 15px; border-radius: 3px;
    border: 1.5px solid #64748b; background-color: #0b1018;
}
QCheckBox::indicator:hover { border-color: #38bdf8; }
QCheckBox::indicator:checked {
    background-color: #2563eb; border: 1.5px solid #60a5fa;
}
QCheckBox::indicator:disabled {
    background-color: #131a24; border-color: #334155;
}
QCheckBox::indicator:checked:disabled {
    background-color: #1e3a8a; border-color: #334155;
}
QSlider::groove:horizontal { height: 6px; background: #1e293b; border-radius: 3px; }
QSlider::handle:horizontal { background: #38bdf8; width: 15px; margin: -5px 0; border-radius: 7px; }
QSlider::handle:horizontal:disabled { background: #475569; }
QSlider::sub-page:horizontal { background: #1d4ed8; border-radius: 3px; }
QSlider::sub-page:horizontal:disabled { background: #334155; }
QScrollArea { background-color: #0d1117; border: none; }
QScrollArea > QWidget > QWidget, QWidget#qt_scrollarea_viewport, #scrollContent { background-color: #0d1117; }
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
      PERM_DRIVE：mode==Offboard 且 armed 且非 OwnerVision 且无 failsafe
      PERM_TUNE ：(!armed 或 mode==Offboard) 且非 OwnerVision
                  （OwnerVision 时 Hub 仅放行 isReadOnlyFrame 白名单，写命令回 BUSY）
    """
    if not snap.get("connected"):
        return "off", "未连接：已禁用全部设备控制与写命令按钮，请先连接串口或 udp:// 端点。", False, False
    tel = snap["telemetry"]
    offboard = tel["mode"] == 3
    armed = tel["armed"]
    vision_owned = vision_ui_state(snap)["vision_owned"]
    tune_ok = ((not armed) or offboard) and not vision_owned
    raw_caps = snap.get("fw_caps")
    can_offboard = True if raw_caps is None else bool(int(raw_caps) & _pgen.CAP_OFFBOARD)

    if tel["failsafe"]:
        if vision_owned:
            return (
                "bad",
                "FAILSAFE：固件已触发故障锁存，且当前由视觉追踪接管。请先点击「一键切回 PC 接管」，确认安全后再重新进入 Offboard + Arm。",
                False,
                tune_ok,
            )
        return (
            "bad",
            "FAILSAFE：固件已因超时/急停/堵转触发故障锁存。确认安全后点击「Offboard + Arm」重新进入。",
            False,
            tune_ok,
        )
    if vision_owned:
        return (
            "info",
            "视觉追踪接管中 (Owner: VISION · TRACK)：PC 底盘、云台与调参/舵机写命令已锁定，Space 急停随时有效。",
            False,
            tune_ok,
        )
    if offboard and armed:
        if snap.get("uart_drive"):
            return ("ok", "PERM_DRIVE ✔ Offboard+Armed：摇杆/键盘/轮控实时生效（150ms 保活，固件 500ms 无帧自动停车）；"
                    "调参与舵机标定同样允许。", True, True)
        return "warn", "Offboard+Armed，但上位机驾驶保活未开启：点击「Offboard + Arm」开启 150ms 续期。", False, True
    if offboard:
        return "warn", "Offboard 但未武装：驾驶命令将返回 NOT_ARMED；调参/舵机允许。点击「Offboard + Arm」开始驾驶。", False, True
    if not armed:
        if not can_offboard:
            return (
                "info",
                f"{tel['mode_name']} 未武装：PERM_TUNE ✔ 可调参、舵机/云台标定、Level；当前固件未启用 Offboard (CAP_OFFBOARD=0)。",
                False,
                True,
            )
        return ("info", f"{tel['mode_name']} 未武装：PERM_TUNE ✔ 可调参、舵机/云台标定、Level；"
                "驾驶需切到 Offboard 并武装。", False, True)
    return ("bad", f"{tel['mode_name']} 已武装（PS2/板载控制中）：调参/舵机返回 BUSY，驾驶返回 UNSUPPORTED。"
            "先解除武装或切到 Offboard。", False, tune_ok)


def _is_stationary(snap: dict) -> bool:
    """对齐 firmware/comm/chassis.go 静止门控：电机 PWM 与上位机下发驱动目标全为零。"""
    tel = snap.get("telemetry") or {}
    return (
        int(tel.get("pwm_l", 0)) == 0
        and int(tel.get("pwm_r", 0)) == 0
        and int(snap.get("cmd_throttle", 0)) == 0
        and int(snap.get("cmd_turn", 0)) == 0
        and int(snap.get("cmd_wheel_l", 0)) == 0
        and int(snap.get("cmd_wheel_r", 0)) == 0
    )


def caps_ui_state(snap: dict) -> dict:
    """从快照中的 fw_caps 与 flags2 推导固件能力防呆矩阵与转向策略状态（零 Qt 依赖）。

    降级铁律：fw_caps 为 None（未连接或旧 5B 固件）时全部外设视为支持，绝不误锁老固件。
    """
    raw_caps = snap.get("fw_caps")
    known = raw_caps is not None
    mask = int(raw_caps) if known else None

    def _has(bit: int) -> bool:
        return True if mask is None else bool(mask & bit)

    steer_servo = _has(_pgen.CAP_STEER_SERVO)
    gimbal = _has(_pgen.CAP_GIMBAL)
    imu = _has(_pgen.CAP_IMU)
    encoders = _has(_pgen.CAP_ENCODERS)
    line = _has(_pgen.CAP_LINE)
    ir = _has(_pgen.CAP_IR)
    sonar_servo = _has(_pgen.CAP_SONAR_SERVO)
    auto_avoid = _has(_pgen.CAP_AUTO_AVOID)
    offboard = _has(_pgen.CAP_OFFBOARD)

    connected = bool(snap.get("connected"))
    tel = snap.get("telemetry") or {}
    has_ext = bool(tel.get("has_ext"))
    armed = bool(tel.get("armed", False))
    steer_ak = bool(int(tel.get("flags2", 0)) & _pgen.FLAG2_STEER_ACKERMANN)
    _, _, _, tune_ok = permission_state(snap)
    vision_owned = vision_ui_state(snap)["vision_owned"]
    stationary = _is_stationary(snap)

    if known and not steer_servo:
        steer_pill = ("AR 差速", PILL_FIXED_AR, "固件无 ch0 前轮舵机，固定差速")
        steer_strategy: Optional[bool] = False
    elif connected and has_ext:
        if steer_ak:
            steer_pill = ("转向 AK", PILL_AK, "当前底盘转向策略：阿克曼 (AK)")
        else:
            steer_pill = ("转向 AR", PILL_AR, "当前底盘转向策略：差速 (AR)")
        steer_strategy = steer_ak
    else:
        steer_pill = ("转向 --", PILL_OFF, "未连接或旧 16B 固件（未上报转向策略）")
        steer_strategy = None

    if known:
        parts = [f"{label}{'✓' if (mask & bit) else '✗'}" for _k, bit, label in CAP_BADGES]
        parts.append(f"Offboard{'✓' if offboard else '✗'}")
        summary_tip = f"固件能力 (0x{mask:04X}): " + " ".join(parts)
    else:
        summary_tip = "固件能力：未上报（兼容模式：所有控件开放）"

    return {
        "known": known,
        "mask": mask,
        "steer_servo": steer_servo,
        "gimbal": gimbal,
        "imu": imu,
        "encoders": encoders,
        "line": line,
        "ir": ir,
        "sonar_servo": sonar_servo,
        "auto_avoid": auto_avoid,
        "offboard": offboard,
        "mode_enabled": {0: True, 1: line, 2: auto_avoid, 3: offboard},
        "steer_pill": steer_pill,
        "steer_strategy": steer_strategy,
        "stationary": stationary,
        "can_switch_steer": bool(connected and steer_servo and tune_ok and not vision_owned and (not armed or stationary)),
        "summary_tip": summary_tip,
    }


def ui_control_matrix(snap: dict) -> dict:
    """前端唯一权威权限/使能/Tooltip 矩阵（零 Qt 依赖）。

    所有控制、模式切换、调参、舵机/云台、Auto-Tune 与视觉三态按钮的
    `(enabled, reason)` 均由此纯函数统一推导，与固件 control.HostAllows /
    firmware/comm 及 edge/agent Hub 仲裁语义 1:1 对齐。
    """
    connected = bool(snap.get("connected"))
    tel = snap.get("telemetry") or {}
    mode_id = int(tel.get("mode", 0))
    offboard = mode_id == 3
    armed = bool(tel.get("armed", False))
    failsafe = bool(tel.get("failsafe", False))
    at_running = bool((snap.get("autotune") or {}).get("running", False))

    vis = vision_ui_state(snap)
    caps = caps_ui_state(snap)
    _level, _perm_text, _drive_ok, tune_ok = permission_state(snap)
    vision_owned = vis["vision_owned"]
    can_stream = vis["can_stream"]
    can_detect = vis["can_detect"]
    stationary = caps["stationary"]

    def _tune_gate(cap_ok: bool, cap_reason: str, ok_tip: str = "", extra_tip: str = "") -> Tuple[bool, str]:
        suffix = f"。{extra_tip}" if extra_tip else ""
        if not connected:
            return False, f"尚未连接设备{suffix}"
        if not cap_ok:
            return False, cap_reason
        if vision_owned:
            return False, f"视觉追踪接管中，写命令已锁定{suffix}"
        if not tune_ok:
            return False, f"非 Offboard 已武装期间（PERM_TUNE 禁止），请先 DISARM 或切至 Offboard{suffix}"
        return True, (extra_tip or ok_tip)

    # 1. 顶栏与只读命令
    stop_ctrl = (
        (True, "Chassis.Stop：最高优先级急停并锁存 Failsafe（全态有效，快捷键 Space）")
        if connected else (False, "尚未连接设备")
    )
    read_ctrl = (
        (True, "发送 System.Ping + System.GetStatus（只读命令，OwnerVision 下亦放行）")
        if connected else (False, "尚未连接设备")
    )
    if not connected:
        disarm_ctrl = (False, "尚未连接设备")
    elif vision_owned:
        disarm_ctrl = (True, "System.SetReady(0)：立即退出视觉追踪并安全撤防（不锁存 Failsafe）")
    elif armed:
        disarm_ctrl = (True, "System.SetReady(0)：安全撤防并停止保活（不锁存 Failsafe，撤防后允许调参）")
    else:
        disarm_ctrl = (False, "当前已处于未武装状态 (DISARMED)")

    offboard_arm_ctrl = _tune_gate(
        caps["offboard"],
        "固件未启用 Offboard (CAP_OFFBOARD=0)",
        "SetMode(Offboard) → SetReady(1) → 开启 150ms SetDrive 保活（可清除 Failsafe 锁存）",
    )

    # 2. 四模式切换（模式 3 Offboard 统一走 enter_link_and_arm）
    mode_cap_reasons = {
        0: "",
        1: "固件未启用循迹能力 (CAP_LINE=0)",
        2: "固件未启用自动避障能力 (CAP_AUTO_AVOID=0)",
        3: "固件未启用 Offboard 能力 (CAP_OFFBOARD=0)",
    }
    mode_ctrls = {}
    for mid in (0, 1, 2, 3):
        ok_tip = (
            "进入 Offboard 并武装，同时开启 150ms 驾驶保活（等同 Offboard + Arm）"
            if mid == 3 else f"切换固件模式至 {MODE_LABELS[mid]}（System.SetMode 0x10）"
        )
        mode_ctrls[mid] = _tune_gate(caps["mode_enabled"][mid], mode_cap_reasons[mid], ok_tip)

    # 3. 转向策略 AK/AR（叠加静止门控）
    if not connected:
        steer_switch_ctrl = (False, "尚未连接设备")
    elif not caps["steer_servo"]:
        steer_switch_ctrl = (False, "固件无 ch0 前轮舵机 (CAP_STEER_SERVO=0)，固定差速")
    elif vision_owned:
        steer_switch_ctrl = (False, "视觉追踪接管中，转向策略切换已锁定")
    elif not tune_ok:
        steer_switch_ctrl = (False, "非 Offboard 已武装期间禁止切换转向策略，请先 DISARM")
    elif armed and not stationary:
        steer_switch_ctrl = (False, "武装行进中禁止切换转向策略，请先归零停车至静止")
    else:
        steer_switch_ctrl = (True, "切换底盘转向策略（CMD_CHASSIS_SET_STEER 0x09，静止态可切换 AK/AR）")

    # 4. 底盘与执行器 / 调参控件（全部受 PERM_TUNE 约束）
    drive_controls_ctrl = (
        (False, "视觉追踪接管中，PC 底盘直控已锁定") if vision_owned else (True, "")
    )
    tune_ctrl = _tune_gate(True, "", "PERM_TUNE 写命令（未武装或 Offboard 模式允许）")
    steer_cmd_tip = "最近下发命令（24B 遥测无独立 ch0 回读）"
    steer_controls_ctrl = _tune_gate(
        caps["steer_servo"],
        "固件未装配 ch0 前轮舵机 (CAP_STEER_SERVO=0)",
        extra_tip=steer_cmd_tip,
    )
    gimbal_controls_ctrl = _tune_gate(
        caps["gimbal"],
        "固件未装配二维云台 (CAP_GIMBAL=0)",
        "二维云台直控（PCA9685 ch2 Yaw / ch3 Pitch）",
    )
    sonar_controls_ctrl = _tune_gate(
        caps["sonar_servo"],
        "固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)",
        "声呐扫描舵机控制（PCA9685 ch1）",
    )
    imu_ctrl = _tune_gate(caps["imu"], "固件未装配 IMU (CAP_IMU=0)")
    line_ctrl = _tune_gate(caps["line"], "固件未装配循迹传感器 (CAP_LINE=0)")
    encoders_ctrl = _tune_gate(caps["encoders"], "固件未装配编码器 (CAP_ENCODERS=0)")

    # 5. 10Hz 遥测开关（固件全态允许，仅受连接与 OwnerVision 限制）
    if not connected:
        tel_toggle_ctrl = (False, "尚未连接设备")
    elif vision_owned:
        tel_toggle_ctrl = (False, "视觉追踪接管中，遥测开关写命令已锁定")
    else:
        tel_toggle_ctrl = (True, "开关 STM32 10Hz 遥测推送（System.SetTelemetry 0x12）")

    # 6. Auto-Tune（未连接允许离线仿真整定；已连接需编码器 + PERM_TUNE）
    if at_running:
        autotune_ctrl = (False, "Auto-Tune 正在运行中")
    elif not connected:
        autotune_ctrl = (True, "未连接设备：点击将使用离线仿真电机模型运行 Auto-Tune")
    elif not caps["encoders"]:
        autotune_ctrl = (False, "固件未装配编码器 (CAP_ENCODERS=0)")
    elif vision_owned:
        autotune_ctrl = (False, "视觉追踪接管中，请先切回 PC 接管")
    elif not tune_ok:
        autotune_ctrl = (False, "非 Offboard 已武装期间禁止启动实机 Auto-Tune，请先 DISARM")
    else:
        autotune_ctrl = (True, "运行速度环 FOPDT + IMC 自动整定（请把车轮架空）")

    # 7. 树莓派视觉三态条与视觉参数
    no_udp_tip = "仅通过 udp:// 连接树莓派 car-agent 且启用视觉插件时可用"
    no_det_tip = "未加载 ONNX 模型（需使用 -model 启动 car-agent）"
    vision_stream_ctrl = (True, "切换为纯图传模式（不控车）") if can_stream else (False, no_udp_tip)
    if can_detect:
        vision_detect_ctrl = (True, "切换为检测叠加模式（不控车）")
    else:
        vision_detect_ctrl = (False, no_det_tip if can_stream else no_udp_tip)

    if not can_stream:
        vision_track_ctrl = (False, no_udp_tip)
    elif not can_detect:
        vision_track_ctrl = (False, no_det_tip)
    elif not caps["offboard"]:
        vision_track_ctrl = (False, "固件未启用 Offboard (CAP_OFFBOARD=0)，无法进入视觉追踪控车")
    elif armed and not offboard:
        vision_track_ctrl = (False, "非 Offboard 已武装（PS2/板载控制中），请先 DISARM 再进入 TRACK 追踪")
    else:
        vision_track_ctrl = (True, "进入视觉追踪控车（Owner: VISION · 自动进入 Offboard + Arm）")

    flat_key = (
        connected,
        mode_id,
        armed,
        failsafe,
        vision_owned,
        stationary,
        at_running,
        caps["known"],
        caps["mask"],
        caps["steer_strategy"],
        vis["is_udp"],
        vis["has_vision"],
        vis["has_detector"],
        vis["vision_mode"],
        stop_ctrl,
        read_ctrl,
        disarm_ctrl,
        offboard_arm_ctrl,
        mode_ctrls[0],
        mode_ctrls[1],
        mode_ctrls[2],
        mode_ctrls[3],
        steer_switch_ctrl,
        drive_controls_ctrl,
        tune_ctrl,
        steer_controls_ctrl,
        gimbal_controls_ctrl,
        sonar_controls_ctrl,
        imu_ctrl,
        line_ctrl,
        encoders_ctrl,
        tel_toggle_ctrl,
        autotune_ctrl,
        vision_stream_ctrl,
        vision_detect_ctrl,
        vision_track_ctrl,
    )

    return {
        "stop": stop_ctrl,
        "read": read_ctrl,
        "disarm": disarm_ctrl,
        "offboard_arm": offboard_arm_ctrl,
        "mode": mode_ctrls,
        "steer_switch": steer_switch_ctrl,
        "drive_controls": drive_controls_ctrl,
        "tune": tune_ctrl,
        "steer_controls": steer_controls_ctrl,
        "gimbal_controls": gimbal_controls_ctrl,
        "sonar_controls": sonar_controls_ctrl,
        "imu_controls": imu_ctrl,
        "line_controls": line_ctrl,
        "encoder_controls": encoders_ctrl,
        "telemetry_toggle": tel_toggle_ctrl,
        "autotune": autotune_ctrl,
        "vision_stream": vision_stream_ctrl,
        "vision_detect": vision_detect_ctrl,
        "vision_track": vision_track_ctrl,
        "flat_key": flat_key,
    }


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

