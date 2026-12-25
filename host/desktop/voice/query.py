"""host/desktop/voice/query.py — 0ms 本地 9 类只读状态查询格式化器（Protocol v2 对齐，零写动作、纯函数无外部依赖）。"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

try:
    import protocol_gen as pgen
    from ui.gating import caps_ui_state, vision_ui_state
except ImportError:
    from .. import protocol_gen as pgen
    from ..ui.gating import caps_ui_state, vision_ui_state

_VISION_MODE_CN = {"track": "视觉追踪", "detect": "仅检测", "stream": "纯图传"}


def _as_int(v: Any) -> Optional[int]:
    if isinstance(v, bool):
        return None
    if isinstance(v, int):
        return v
    if isinstance(v, float) and math.isfinite(v):
        return int(round(v))
    return None


def _as_float(v: Any) -> Optional[float]:
    if isinstance(v, bool):
        return None
    return float(v) if isinstance(v, (int, float)) and math.isfinite(float(v)) else None


class QueryResponder:
    """0ms 只读状态查询格式化器：直接读取 CarSession.snapshot()，全程零写动作。"""

    BATTERY_UNSUPPORTED_MSG = "当前固件遥测未接入电池电压检测，无法查询电量"

    @staticmethod
    def _sonar_dir_label(ang: int) -> str:
        if ang >= 160:
            return "正左"
        if ang >= 115:
            return "左前"
        if ang >= 65:
            return "正前"
        if ang >= 25:
            return "右前"
        return "正右"

    @classmethod
    def format(cls, topic: str, snap: Dict[str, Any]) -> str:
        t = str(topic or "overview").strip().lower()
        if t == "battery":
            return cls.BATTERY_UNSUPPORTED_MSG
        connected = bool(snap.get("connected"))
        tel, caps, vis = (snap.get("telemetry") or {}), caps_ui_state(snap), vision_ui_state(snap)

        if t == "link":
            if not connected:
                return "当前未连接小车"
            port = snap.get("port") or ("UDP" if snap.get("is_udp") else "串口")
            age = snap.get("telemetry_age_s")
            age_txt = f"遥测正常({float(age):.2f}s前)" if age is not None else "尚未收到遥测"
            return f"已连接 {port}，{age_txt}，{'PS2已连' if tel.get('ps2_ok') else 'PS2未连'}"
        if not connected:
            return "当前未连接小车，无法查询实时遥测状态"

        mode_name = str(tel.get("mode_name") or pgen.MODE_NAMES.get(int(tel.get("mode", 0)), "RC"))
        armed_txt = "已武装" if tel.get("armed") else "未武装"
        fs_txt = f"，故障锁存({tel.get('failsafe_reason_name', 'FAILSAFE')})" if tel.get("failsafe") else ""
        owner_txt = "视觉" if vis["vision_owned"] else "PC"
        vmode_txt = _VISION_MODE_CN.get(vis["vision_mode"], vis["vision_mode"] or "未启用")

        if t == "mode":
            vis_part = f"，视觉{vmode_txt}" if (vis["is_udp"] and vis["has_vision"]) else ""
            return f"当前底盘模式 {mode_name}（{armed_txt}{fs_txt}），控制权 {owner_txt}{vis_part}"

        if t == "distance":
            dv = _as_int(tel.get("distance_mm", pgen.DISTANCE_INVALID))
            valid = dv is not None and dv != pgen.DISTANCE_INVALID and 0 < dv < 0xFFFF
            dist_txt = f"前方超声距离 {dv}mm（{dv / 10.0:.1f}cm）" if valid else "前方超声无有效回波（无效读数）"
            ir_mask = int(tel.get("ir_mask", 0) or 0)
            ir_txt = ("左右红外均空闲", "左红外触发", "右红外触发", "左右红外均触发")[ir_mask & 0x03]
            return f"{dist_txt}，{'前方遇障' if tel.get('obstacle') else '无近距障碍'}，{ir_txt}"

        if t == "gimbal":
            if not caps["gimbal"]:
                return "当前固件未装配二维云台 (CAP_GIMBAL=0)"
            rp = _as_int(tel.get("gimbal_pitch_deg", pgen.ANGLE_INVALID))
            ry = _as_int(tel.get("gimbal_yaw_deg", pgen.ANGLE_INVALID))
            p_ok = rp is not None and 0 <= rp <= 180
            y_ok = ry is not None and 0 <= ry <= 180
            if p_ok and y_ok:
                return f"云台当前俯仰 {rp}°、水平 {ry}°"
            if p_ok:
                return f"云台当前俯仰 {rp}°，水平角为无效读数"
            return f"云台俯仰角为无效读数，当前水平 {ry}°" if y_ok else "云台当前俯仰与水平角均为无效读数"

        if t == "sonar":
            if not caps["sonar_servo"]:
                return "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)"
            sv = _as_int(tel.get("sonar_deg", pgen.ANGLE_INVALID))
            return "声呐舵机当前角度为无效读数" if (sv is None or not (0 <= sv <= 180)) else f"声呐舵机当前 {sv}°（{cls._sonar_dir_label(sv)}）"

        if t == "imu":
            if not caps["imu"]:
                return "当前固件未装配 IMU (CAP_IMU=0)"
            if not tel.get("imu_ok", False):
                return "IMU 未就绪或故障 (imu_ok=False)，偏航角为无效读数"
            yaw = _as_float(tel.get("yaw_deg"))
            return "IMU 偏航角为无效读数" if yaw is None else f"IMU 正常，当前偏航角 {yaw:+.1f}°"

        if t == "speed":
            lvl = snap.get("level", tel.get("level", 0))
            st_flag = caps["steer_strategy"]
            steer_txt = "阿克曼(AK)" if st_flag is True else ("差速(AR)" if st_flag is False else "未知")
            cl = bool(tel.get("closed_loop", snap.get("closed_loop", False)))
            return f"速度档 {lvl}，转向策略 {steer_txt}，速度闭环{'开' if cl else '关'}，当前轮速 {int(tel.get('speed_l', 0) or 0)}/{int(tel.get('speed_r', 0) or 0)}"

        # overview
        dv = _as_int(tel.get("distance_mm", pgen.DISTANCE_INVALID))
        dist_brief = f"障碍{dv}mm" if (dv is not None and dv != pgen.DISTANCE_INVALID and 0 < dv < 0xFFFF) else "障碍无有效回波"
        rp = _as_int(tel.get("gimbal_pitch_deg", pgen.ANGLE_INVALID))
        ry = _as_int(tel.get("gimbal_yaw_deg", pgen.ANGLE_INVALID))
        gm_brief = f"云台P{rp}°/Y{ry}°" if (rp is not None and ry is not None and 0 <= rp <= 180 and 0 <= ry <= 180) else "云台无效读数"
        parts = [f"{mode_name}({armed_txt}{fs_txt})", dist_brief, gm_brief]
        if vis["is_udp"] and vis["has_vision"]:
            parts.append(f"视觉{vmode_txt}({owner_txt})")
        return " · ".join(parts)

    @classmethod
    def format_steps(cls, steps: List[Dict[str, Any]], snap: Dict[str, Any]) -> str:
        return "；".join(cls.format(str(s.get("topic") or "overview"), snap) for s in steps)
