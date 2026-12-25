"""host/desktop/ui/gating.py — 零 Qt 依赖的权限/能力/控件使能矩阵、循迹误差与关键点过滤。

线程与依赖约定：
  - 纯函数模块，零 Qt 依赖，可在任意线程与无头测试环境中调用。

核心安全不变量：
  - 急停 STOP 按钮在 `connected or autotune_running` 时恒为可用（最高优先级，绝不在 Auto-Tune 期间置灰）；
  - 所有控件使能与提示文案均由纯函数 ui_control_matrix() 统一推导，可在无头环境 100% 单元测试。
"""
from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Optional, Tuple

try:
    import protocol_gen as _pgen
except ImportError:
    from .. import protocol_gen as _pgen

try:
    from ui.theme import MODE_LABELS, PILL_AK, PILL_AR, PILL_FIXED_AR, PILL_OFF
except ImportError:
    from .theme import MODE_LABELS, PILL_AK, PILL_AR, PILL_FIXED_AR, PILL_OFF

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

LINE_WEIGHTS = (-200, -100, 0, 100, 200)
SONAR_STOP_MM = 350
DEFAULT_UDP_PRESETS = ("udp://127.0.0.1:9000", "demo://akeman", "demo://arcade")


def line_error(mask: int) -> Optional[int]:
    """复现 firmware/control/line.go LineError：有效路的权重整数平均；全灭返回 None。"""
    active = [LINE_WEIGHTS[i] for i in range(5) if mask & (1 << i)]
    if not active:
        return None
    return int(sum(active) / len(active))


def vision_ui_state(snap: Dict[str, Any]) -> Dict[str, Any]:
    """从 CarSession 快照推导 UDP 视觉与控制权 UI 状态（零 Qt 依赖）。"""
    connected = bool(snap.get("connected", False))
    is_udp = connected and bool(snap.get("is_udp", False))
    ag = (snap.get("agent") or {}) if is_udp else {}
    has_vision = bool(ag.get("has_vision", False))
    has_detector = bool(ag.get("has_detector", False))
    owner = str(ag.get("owner") or "").strip().lower()
    track_mode = str(ag.get("track_mode") or "").strip()
    vmode = str(ag.get("vision_mode") or "").strip().lower()
    if is_udp and has_vision and not vmode:
        vmode = _pgen.VISION_TRACK if owner == _pgen.OWNER_VISION else (_pgen.VISION_DETECT if has_detector else _pgen.VISION_STREAM)
    vision_owned = bool(is_udp and (owner == _pgen.OWNER_VISION or vmode == _pgen.VISION_TRACK))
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


def permission_state(snap: Dict[str, Any], *, vis: Optional[Dict[str, Any]] = None) -> Tuple[str, str, bool, bool]:
    """推导权限等级与横幅文案，返回 (level, text, drive_ok, write_ok)。"""
    at_running = bool((snap.get("autotune") or {}).get("running", False))
    if not snap.get("connected"):
        if at_running:
            return "warn", "Auto-Tune 离线仿真整定运行中（可随时点击急停 STOP 中止）。", False, False
        return "off", "未连接：已禁用全部设备控制与写命令按钮，请先连接串口、udp:// 或 demo:// 端点。", False, False

    tel = snap.get("telemetry") or {}
    offboard = int(tel.get("mode", 0)) == _pgen.MODE_OFFBOARD
    armed = bool(tel.get("armed", False))
    vision_owned = (vis if vis is not None else vision_ui_state(snap))["vision_owned"]
    raw_caps = snap.get("fw_caps")
    can_offboard = True if raw_caps is None else bool(int(raw_caps) & _pgen.CAP_OFFBOARD)

    if tel.get("failsafe"):
        if vision_owned:
            return (
                "bad",
                "FAILSAFE：固件已锁存且当前由视觉接管。请先切回 PC 接管，确认安全后再进入 Offboard + Arm。",
                False,
                False,
            )
        if not can_offboard:
            return (
                "bad",
                "FAILSAFE：固件故障锁存（CAP_OFFBOARD=0），请通过遥控器或切换模式确认安全后恢复。",
                False,
                True,
            )
        return (
            "bad",
            "FAILSAFE：固件已因超时/急停/堵转触发故障锁存。确认安全后点击「Offboard + Arm」清除锁存。",
            False,
            True,
        )
    if at_running:
        return (
            "warn",
            "Auto-Tune 在线整定中（共享活跃连接，遥测与红色急停 STOP 保持 100% 实时有效）。",
            False,
            False,
        )
    if vision_owned:
        return (
            "info",
            "视觉追踪接管中 (Owner: VISION · TRACK)：PC 底盘、云台与调参写命令已锁定，Space 急停随时有效。",
            False,
            False,
        )
    if offboard and armed:
        age = snap.get("telemetry_age_s")
        if age is not None and float(age) > 1.5:
            return "warn", f"遥测超时 ({float(age):.1f}s)：Offboard+Armed 但未收到最新遥测，请检查链路。", False, True
        if snap.get("uart_drive"):
            return (
                "ok",
                "PERM_DRIVE ✔ Offboard+Armed：摇杆/键盘/轮控实时生效（150ms 保活，固件 500ms 断连自动停车）。",
                True,
                True,
            )
        return "warn", "Offboard+Armed，但上位机驾驶保活未开启：点击「Offboard + Arm」开启 150ms 续期。", False, True
    if offboard:
        return "warn", "Offboard 但未武装：驾驶命令将返回 NOT_ARMED；调参/舵机可用。点击「Offboard + Arm」武装。", False, True
    state_desc = "已武装（PS2/板载控制中）" if armed else "未武装"
    mode_name = str(tel.get("mode_name") or _pgen.MODE_NAMES.get(int(tel.get("mode", 0)), "RC"))
    if not can_offboard:
        return "info", f"{mode_name} {state_desc}：可调参/舵机标定与切模式；当前固件未启用 Offboard。", False, True
    return "info", f"{mode_name} {state_desc}：可随时调参、舵机/云台标定与切模式；直控驾驶需 Offboard + Arm。", False, True


def _is_stationary(snap: Dict[str, Any]) -> bool:
    """对齐 firmware/comm/chassis.go 静止门控：遥测新鲜且轮速、油门、机动与下发目标均为静止。"""
    tel = snap.get("telemetry") or {}
    age = snap.get("telemetry_age_s")
    if age is not None and float(age) > 1.5:
        return False
    if int(tel.get("maneuver_state", _pgen.MANEUVER_IDLE)) == _pgen.MANEUVER_RUNNING:
        return False
    return (
        int(tel.get("speed_l", 0)) == 0
        and int(tel.get("speed_r", 0)) == 0
        and int(tel.get("throttle", 0)) == 0
        and int(tel.get("turn", 0)) == 0
        and int(snap.get("cmd_throttle", 0)) == 0
        and int(snap.get("cmd_turn", 0)) == 0
        and int(snap.get("cmd_wheel_l", 0)) == 0
        and int(snap.get("cmd_wheel_r", 0)) == 0
    )


def caps_ui_state(snap: Dict[str, Any]) -> Dict[str, Any]:
    """从 fw_caps 与 Protocol v2 flags2 推导固件能力防呆矩阵与转向策略状态。"""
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
    armed = bool(tel.get("armed", False))
    steer_ak = bool(tel.get("steer_ackermann", bool(int(tel.get("flags2", 0)) & _pgen.FLAG2_STEER_ACKERMANN)))
    vision_owned = vision_ui_state(snap)["vision_owned"]
    stationary = _is_stationary(snap)

    if known and not steer_servo:
        steer_pill = ("AR 差速", PILL_FIXED_AR, "固件无 ch0 前轮舵机，固定差速")
        steer_strategy: Optional[bool] = False
    elif connected:
        if steer_ak:
            steer_pill = ("转向 AK", PILL_AK, "当前底盘转向策略：阿克曼 (AK)")
        else:
            steer_pill = ("转向 AR", PILL_AR, "当前底盘转向策略：差速 (AR)")
        steer_strategy = steer_ak
    else:
        steer_pill = ("转向 --", PILL_OFF, "未连接")
        steer_strategy = None

    if known:
        parts = [f"{label}{'✓' if (mask & bit) else '✗'}" for _k, bit, label in CAP_BADGES]
        parts.append(f"Offboard{'✓' if offboard else '✗'}")
        summary_tip = f"固件能力 (0x{mask:04X}): " + " ".join(parts)
    else:
        summary_tip = "固件能力：待 Status 上报（兼容模式：控件开放）"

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
        "can_switch_steer": bool(connected and steer_servo and not vision_owned and (not armed or stationary)),
        "summary_tip": summary_tip,
    }


def ui_control_matrix(
    snap: Dict[str, Any],
    *,
    vis: Optional[Dict[str, Any]] = None,
    caps: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """前端唯一权威权限/使能/Tooltip 矩阵（零 Qt 依赖）。

    铁律：stop 按钮在 `connected or autotune_running` 时恒可用（最高优先级）。
    """
    connected = bool(snap.get("connected"))
    tel = snap.get("telemetry") or {}
    mode_id = int(tel.get("mode", 0))
    armed = bool(tel.get("armed", False))
    failsafe = bool(tel.get("failsafe", False))
    at_running = bool((snap.get("autotune") or {}).get("running", False))

    vis = vis if vis is not None else vision_ui_state(snap)
    caps = caps if caps is not None else caps_ui_state(snap)
    vision_owned = vis["vision_owned"]
    can_stream = vis["can_stream"]
    can_detect = vis["can_detect"]
    stationary = caps["stationary"]

    def _write_gate(cap_ok: bool, cap_reason: str, ok_tip: str = "") -> Tuple[bool, str]:
        if not connected:
            return False, "尚未连接设备"
        if at_running:
            return False, "Auto-Tune 运行中，写命令暂锁（急停 STOP 随时可用）"
        if not cap_ok:
            return False, cap_reason
        if vision_owned:
            return False, "视觉追踪接管中，写命令已锁定"
        return True, ok_tip

    # 1. 最高优先级急停：connected 或 autotune_running 时恒可用！
    stop_ctrl = (
        (True, "System.Stop：最高优先级急停（含中止 Auto-Tune，全态有效，快捷键 Space）")
        if (connected or at_running)
        else (False, "尚未连接设备")
    )
    read_ctrl = (
        (True, "发送 System.Ping + System.Status（只读命令，OwnerVision 下亦放行）")
        if connected
        else (False, "尚未连接设备")
    )
    if not connected:
        disarm_ctrl = (False, "尚未连接设备")
    elif vision_owned:
        disarm_ctrl = (True, "System.SetReady(0)：立即退出视觉追踪并安全撤防（不锁存 Failsafe）")
    elif armed:
        disarm_ctrl = (True, "System.SetReady(0)：安全撤防并停止保活（不锁存 Failsafe）")
    else:
        disarm_ctrl = (False, "当前已处于未武装状态 (DISARMED)")

    offboard_arm_ctrl = _write_gate(
        caps["offboard"],
        "固件未启用 Offboard (CAP_OFFBOARD=0)",
        "SetMode(Offboard) → SetReady(1) → 开启 150ms 保活（可清除 Failsafe 锁存）",
    )

    mode_cap_reasons = {
        0: "",
        1: "固件未启用循迹能力 (CAP_LINE=0)",
        2: "固件未启用自动避障能力 (CAP_AUTO_AVOID=0)",
        3: "固件未启用 Offboard 能力 (CAP_OFFBOARD=0)",
    }
    mode_ctrls = {
        mid: _write_gate(
            caps["mode_enabled"][mid],
            mode_cap_reasons[mid],
            "进入 Offboard 并武装（含 150ms 保活）"
            if mid == 3
            else f"切换固件模式至 {MODE_LABELS[mid]}（切换自动撤防）",
        )
        for mid in (0, 1, 2, 3)
    }

    if not connected:
        steer_switch_ctrl = (False, "尚未连接设备")
    elif at_running:
        steer_switch_ctrl = (False, "Auto-Tune 运行中，暂锁转向策略切换")
    elif not caps["steer_servo"]:
        steer_switch_ctrl = (False, "固件无 ch0 前轮舵机 (CAP_STEER_SERVO=0)，固定差速")
    elif vision_owned:
        steer_switch_ctrl = (False, "视觉追踪接管中，转向策略切换已锁定")
    elif armed and not stationary:
        steer_switch_ctrl = (False, "武装行进中禁止切换转向策略，请先停车静止")
    else:
        steer_switch_ctrl = (True, "切换底盘转向策略（静止态可切换 AK/AR）")

    if not connected:
        drive_controls_ctrl = (False, "尚未连接设备")
        drive_disabled_reason = "未连接"
    elif at_running:
        drive_controls_ctrl = (False, "Auto-Tune 正在驱动车轮，手动驾驶已锁定")
        drive_disabled_reason = "Auto-Tune 运行中（急停随时可用）"
    elif vision_owned:
        drive_controls_ctrl = (False, "视觉追踪接管中，PC 底盘直控已锁定")
        drive_disabled_reason = "视觉追踪接管中（PC 已锁定）"
    else:
        drive_controls_ctrl = (True, "")
        drive_disabled_reason = ""

    tune_ctrl = _write_gate(True, "", "调整速度档（Chassis.SetLevel 0x04）")
    steer_controls_ctrl = _write_gate(
        caps["steer_servo"],
        "固件未装配 ch0 前轮舵机 (CAP_STEER_SERVO=0)",
        "ch0 前轮转向控制（Protocol v2 遥测独立回读 SteerDeg）",
    )
    gimbal_controls_ctrl = _write_gate(
        caps["gimbal"],
        "固件未装配二维云台 (CAP_GIMBAL=0)",
        "二维云台直控（PCA9685 ch2 Yaw / ch3 Pitch）",
    )
    sonar_controls_ctrl = _write_gate(
        caps["sonar_servo"],
        "固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)",
        "声呐扫描舵机控制（PCA9685 ch1）",
    )
    imu_ctrl = _write_gate(caps["imu"], "固件未装配 IMU (CAP_IMU=0)")
    line_ctrl = _write_gate(caps["line"], "固件未装配循迹传感器 (CAP_LINE=0)")
    encoders_ctrl = _write_gate(caps["encoders"], "固件未装配编码器 (CAP_ENCODERS=0)")
    tel_toggle_ctrl = _write_gate(True, "", "开关 STM32 10Hz 遥测推送（System.SetTelemetry 0x12）")

    if at_running:
        autotune_ctrl = (False, "Auto-Tune 正在运行中")
    elif not connected:
        autotune_ctrl = (True, "未连接设备：点击将使用离线仿真电机模型运行 Auto-Tune")
    elif not caps["encoders"]:
        autotune_ctrl = (False, "固件未装配编码器 (CAP_ENCODERS=0)")
    elif vision_owned:
        autotune_ctrl = (False, "视觉追踪接管中，请先切回 PC 接管")
    else:
        autotune_ctrl = (True, "运行速度环 FOPDT + IMC 自动整定（复用当前连接，急停随时有效）")

    no_udp_tip = "仅通过 udp://（或 demo）连接启用视觉插件时可用"
    no_det_tip = "未加载 ONNX 模型（需使用 -model 启动 car-agent）"
    vision_stream_ctrl = (True, "切换为纯图传模式（不控车）") if (can_stream and not at_running) else (False, no_udp_tip)
    vision_detect_ctrl = (
        (True, "切换为检测叠加模式（不控车）")
        if (can_detect and not at_running)
        else (False, no_det_tip if can_stream else no_udp_tip)
    )
    if not can_stream:
        vision_track_ctrl = (False, no_udp_tip)
    elif not can_detect:
        vision_track_ctrl = (False, no_det_tip)
    elif at_running:
        vision_track_ctrl = (False, "Auto-Tune 运行中禁止切换视觉追踪")
    elif not caps["offboard"]:
        vision_track_ctrl = (False, "固件未启用 Offboard (CAP_OFFBOARD=0)，无法进入视觉追踪控车")
    else:
        vision_track_ctrl = (True, "进入视觉追踪控车（Owner: VISION）")

    res = {
        "stop": stop_ctrl,
        "read": read_ctrl,
        "disarm": disarm_ctrl,
        "offboard_arm": offboard_arm_ctrl,
        "mode": mode_ctrls,
        "steer_switch": steer_switch_ctrl,
        "drive_controls": drive_controls_ctrl,
        "drive_disabled_reason": drive_disabled_reason,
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
    }
    res["flat_key"] = (
        connected, mode_id, armed, failsafe, vision_owned, stationary, at_running,
        caps["known"], caps["mask"], caps["steer_strategy"],
        vis["is_udp"], vis["has_vision"], vis["has_detector"], vis["vision_mode"],
        drive_disabled_reason,
        tuple(mode_ctrls[i] for i in range(4)),
        tuple(v for k, v in res.items() if k not in ("mode", "drive_disabled_reason")),
    )
    return res


def build_port_options(
    serial_ports: Iterable[str],
    prefer: str = "",
    last_port: str = "",
) -> Tuple[List[str], str]:
    """合并物理串口、UDP/Demo 预置与记忆地址，去重保序返回 (候选列表, 默认选中项)。"""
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


def _finite_number(val: Any) -> Optional[float]:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return None
    f = float(val)
    return f if math.isfinite(f) else None


def filter_keypoints(
    raw_kps: Any,
    frame_w: float,
    frame_h: float,
) -> Tuple[str, List[Optional[Tuple[float, float, float]]]]:
    """校验并过滤 5 点人脸 / 17 点 COCO 骨架关键点（同时兼容 dict {x,y,conf} 与 [x,y,conf]）。"""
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
        if isinstance(kp, dict):
            x = _finite_number(kp.get("x"))
            y = _finite_number(kp.get("y"))
            c = _finite_number(kp.get("conf"))
        elif isinstance(kp, (list, tuple)) and len(kp) >= 3:
            x = _finite_number(kp[0])
            y = _finite_number(kp[1])
            c = _finite_number(kp[2])
        else:
            pts.append(None)
            continue
        if (
            x is None or y is None or c is None
            or x < 0.0 or x > fw or y < 0.0 or y > fh
            or c < min_conf
        ):
            pts.append(None)
            continue
        pts.append((x, y, c))
    return kind, pts
