"""STM32 双车 Protocol v2 串口二进制协议（Python 编解码与流式解析器）。

帧格式（大端序，总长 = 10 + LEN，LEN <= 32）：
  [0..1]   SYNC      0xAA 0x55
  [2]      VERSION   0x02
  [3]      TYPE      0x01 REQ / 0x02 RSP / 0x03 EVT
  [4]      DEV       设备号
  [5]      CMD       命令号
  [6]      SEQ       请求/应答配对序号 0..255
  [7]      LEN       载荷长度 0..32
  [8..8+L) PAYLOAD   命令载荷或 24B 紧凑遥测
  [8+L]    CRC8      CRC-8/ATM (poly=0x07, init=0x00)，覆盖 VERSION..PAYLOAD
  [9+L]    TAIL      0xED

常量全部由 scripts/gen-protocol.py 从 pkg/protocol/schema.json 生成至 protocol_gen.py。
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

_PROTO_DIR = str(Path(__file__).resolve().parent)
if _PROTO_DIR not in sys.path:
    sys.path.insert(0, _PROTO_DIR)

from protocol_gen import *  # noqa: E402,F401,F403

# 24B 紧凑遥测 v2 结构（与 pkg/protocol/telemetry.go 逐字节对齐）
_TELEMETRY_FMT = ">BBBBbbHBBhhhBBBBHh"
assert struct.calcsize(_TELEMETRY_FMT) == TELEMETRY_LEN


def _build_crc8_lut() -> bytes:
    lut = bytearray(256)
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ CRC_POLY) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        lut[i] = c
    return bytes(lut)


_CRC8_LUT = _build_crc8_lut()


def crc8(data: bytes) -> int:
    """计算 CRC-8/ATM（poly=0x07, init=0x00, 无反射无异或）；crc8(b'123456789') == 0xF4。"""
    lut = _CRC8_LUT
    crc = 0
    for b in data:
        crc = lut[crc ^ b]
    return crc


def encode_frame(frame_type: int, dev: int, cmd: int, seq: int, payload: bytes = b"") -> bytes:
    """编码任意 Protocol v2 帧（REQ/RSP/EVT）；payload 超过 MAX_PAYLOAD 时抛出 ValueError。"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload length {len(payload)} exceeds MAX_PAYLOAD ({MAX_PAYLOAD})")
    body = bytes([VERSION, frame_type & 0xFF, dev & 0xFF, cmd & 0xFF, seq & 0xFF, len(payload)]) + payload
    return SYNC + body + bytes([crc8(body), TAIL])


def encode_request(dev: int, cmd: int, seq: int, payload: bytes = b"") -> bytes:
    """编码一条 Protocol v2 REQ 请求帧。"""
    return encode_frame(TYPE_REQ, dev, cmd, seq, payload)


def pack_sensor_bits(ir_mask: int, line_mask: int) -> int:
    """打包紧凑传感器字节：b0:IR_L, b1:IR_R, b2..b6:LINE_1..5。"""
    return (int(ir_mask) & (SENSOR_IR_LEFT | SENSOR_IR_RIGHT)) | ((int(line_mask) & 0x1F) << SENSOR_LINE_SHIFT)


def unpack_sensor_bits(sensor_bits: int) -> Tuple[int, int]:
    """解包紧凑传感器字节，返回 (ir_mask, line_mask)。"""
    sb = int(sensor_bits) & 0xFF
    return sb & (SENSOR_IR_LEFT | SENSOR_IR_RIGHT), (sb & SENSOR_LINE_MASK) >> SENSOR_LINE_SHIFT


def pack_flags2(*, ackermann: bool = False, mailbox_ovf: bool = False, maneuver_state: int = MANEUVER_IDLE) -> int:
    """打包 Flags2 扩展标志字节。"""
    f = 0
    if ackermann:
        f |= FLAG2_STEER_ACKERMANN
    if mailbox_ovf:
        f |= FLAG2_MAILBOX_OVF
    f |= (int(maneuver_state) << FLAG2_MANEUVER_SHIFT) & FLAG2_MANEUVER_MASK
    return f


def unpack_maneuver_state(flags2: int) -> int:
    """从 Flags2 提取闭环机动原语状态（MANEUVER_IDLE..MANEUVER_ABORTED）。"""
    return (int(flags2) & FLAG2_MANEUVER_MASK) >> FLAG2_MANEUVER_SHIFT


def encode_telemetry_payload(
    *,
    mode: int = MODE_RC,
    flags: int = 0,
    flags2: int = 0,
    failsafe_reason: int = FAILSAFE_NONE,
    throttle: int = 0,
    turn: int = 0,
    distance_mm: int = DISTANCE_INVALID,
    sensor_bits: int = 0,
    level: int = 0,
    yaw_cdeg: int = 0,
    speed_l: int = 0,
    speed_r: int = 0,
    steer_deg: int = ANGLE_INVALID,
    sonar_deg: int = ANGLE_INVALID,
    gimbal_yaw_deg: int = ANGLE_INVALID,
    gimbal_pitch_deg: int = ANGLE_INVALID,
    uptime_ms16: int = 0,
    odom_delta: int = 0,
) -> bytes:
    """打包 24 字节 Protocol v2 遥测载荷（大端序，与 pkg/protocol/telemetry.go 逐字节一致）。"""
    return struct.pack(
        _TELEMETRY_FMT,
        int(mode) & 0xFF,
        int(flags) & 0xFF,
        int(flags2) & 0xFF,
        int(failsafe_reason) & 0xFF,
        max(-128, min(127, int(throttle))),
        max(-128, min(127, int(turn))),
        int(distance_mm) & 0xFFFF,
        int(sensor_bits) & 0xFF,
        int(level) & 0xFF,
        max(-32768, min(32767, int(yaw_cdeg))),
        max(-32768, min(32767, int(speed_l))),
        max(-32768, min(32767, int(speed_r))),
        int(steer_deg) & 0xFF,
        int(sonar_deg) & 0xFF,
        int(gimbal_yaw_deg) & 0xFF,
        int(gimbal_pitch_deg) & 0xFF,
        int(uptime_ms16) & 0xFFFF,
        max(-32768, min(32767, int(odom_delta))),
    )


def decode_telemetry(payload: bytes) -> Optional[Dict[str, Any]]:
    """严格解析 24 字节 Protocol v2 遥测载荷（拒绝非 24B 载荷）。"""
    if len(payload) != TELEMETRY_LEN:
        return None
    (
        mode, flags, flags2, fs_reason, throttle, turn, dist_mm,
        sensor_bits, level, yaw_cdeg, speed_l, speed_r,
        steer_deg, sonar_deg, gimbal_yaw_deg, gimbal_pitch_deg,
        uptime_ms16, odom_delta,
    ) = struct.unpack_from(_TELEMETRY_FMT, payload, 0)
    ir_mask, line_mask = unpack_sensor_bits(sensor_bits)
    maneuver_state = unpack_maneuver_state(flags2)
    return {
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, f"M{mode}"),
        "flags": flags,
        "flags2": flags2,
        "failsafe_reason": fs_reason,
        "failsafe_reason_name": FAILSAFE_NAMES.get(fs_reason, f"R{fs_reason}"),
        "throttle": throttle,
        "turn": turn,
        "distance_mm": dist_mm,
        "sensor_bits": sensor_bits,
        "ir_mask": ir_mask,
        "line_mask": line_mask,
        "level": level,
        "yaw_cdeg": yaw_cdeg,
        "yaw_deg": yaw_cdeg / 100.0,
        "speed_l": speed_l,
        "speed_r": speed_r,
        "steer_deg": steer_deg,
        "sonar_deg": sonar_deg,
        "gimbal_yaw_deg": gimbal_yaw_deg,
        "gimbal_pitch_deg": gimbal_pitch_deg,
        "uptime_ms16": uptime_ms16,
        "odom_delta": odom_delta,
        "armed": bool(flags & FLAG_ARMED),
        "ps2_ok": bool(flags & FLAG_PS2_OK),
        "avoiding": bool(flags & FLAG_AVOIDING),
        "obstacle": bool(flags & FLAG_OBSTACLE),
        "imu_ok": bool(flags & FLAG_IMU_OK),
        "line_active": bool(flags & FLAG_LINE_ACTIVE),
        "closed_loop": bool(flags & FLAG_CLOSED_LOOP),
        "failsafe": bool(flags & FLAG_FAILSAFE),
        "steer_ackermann": bool(flags2 & FLAG2_STEER_ACKERMANN),
        "mailbox_ovf": bool(flags2 & FLAG2_MAILBOX_OVF),
        "maneuver_state": maneuver_state,
        "maneuver_state_name": MANEUVER_NAMES.get(maneuver_state, f"M{maneuver_state}"),
    }


def decode_status(payload: bytes) -> Optional[Dict[str, Any]]:
    """解析 Protocol v2 System.Status 固定 7 字节成功响应：[result, mode, armed, level, flags, caps_hi, caps_lo]。"""
    if len(payload) != 7 or payload[0] != RESULT_OK:
        return None
    mode, armed, level, flags, caps = struct.unpack_from(">BBBBH", payload, 1)
    return {
        "result": RESULT_OK,
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, f"M{mode}"),
        "armed": bool(armed),
        "level": level,
        "flags": flags,
        "caps": caps,
    }


# ---------------------------------------------------------------------------- 命令载荷构造辅助
def pack_drive(throttle: int, turn: int) -> bytes:
    """打包 Chassis.Drive 载荷（-100..+100 %）。"""
    return struct.pack(">bb", max(-100, min(100, int(throttle))), max(-100, min(100, int(turn))))


def pack_wheel(left: int, right: int) -> bytes:
    """打包 Chassis.Wheel 载荷（-100..+100 %）。"""
    return struct.pack(">bb", max(-100, min(100, int(left))), max(-100, min(100, int(right))))


def pack_pid3(kp: int, ki: int, kd: int) -> bytes:
    """打包三项 int16 PID/航向参数载荷（×1000 或 0.01°）。"""
    return struct.pack(
        ">hhh",
        max(-32768, min(32767, int(kp))),
        max(-32768, min(32767, int(ki))),
        max(-32768, min(32767, int(kd))),
    )


def pack_max_pulses(left: int, right: int) -> bytes:
    """打包 Chassis.SetMaxPulses 载荷（>0）。"""
    return struct.pack(">HH", max(1, min(65535, int(left))), max(1, min(65535, int(right))))


def pack_turn_angle(delta_cdeg: int, max_speed_pct: int, timeout_ms: int) -> bytes:
    """打包 Chassis.TurnAngle 5B 载荷（CCW 左转为正、CW 右转为负，单位 0.01°）。"""
    if not (-32768 <= int(delta_cdeg) <= 32767):
        raise ValueError(f"delta_cdeg out of int16 range: {delta_cdeg}")
    return struct.pack(
        ">hBH",
        int(delta_cdeg),
        max(1, min(100, int(max_speed_pct))),
        max(1, min(65535, int(timeout_ms))),
    )


def pack_drive_dist(dist_pulses: int, max_speed_pct: int, *, hold_heading: bool = True, timeout_ms: int = 5000) -> bytes:
    """打包 Chassis.DriveDist 8B 载荷（平均编码器脉冲，正向为前进，负向为后退）。"""
    flags = DRIVE_DIST_HOLD_HEADING if hold_heading else 0
    return struct.pack(
        ">iBBH",
        int(dist_pulses),
        max(1, min(100, int(max_speed_pct))),
        flags,
        max(1, min(65535, int(timeout_ms))),
    )


def pack_gimbal(pitch: int, yaw: int) -> bytes:
    """打包 Steering.SetGimbal 2B 载荷（0..180°）。"""
    return bytes([max(0, min(180, int(pitch))), max(0, min(180, int(yaw)))])


class Parser:
    """滑动窗口 Protocol v2 帧解析器：抗分片、粘包与串口调试噪声，永不死锁。"""

    def __init__(self) -> None:
        self.buf = bytearray()

    def feed(self, data: bytes) -> List[Dict[str, Any]]:
        """追加字节流并返回所有完整校验通过的帧字典列表。"""
        packets, _noise = self.feed_ex(data)
        return packets

    def feed_ex(self, data: bytes) -> Tuple[List[Dict[str, Any]], bytes]:
        """追加字节流并返回 (完整帧列表, 被跳过的非协议原始噪声字节)。"""
        self.buf.extend(data)
        packets: List[Dict[str, Any]] = []
        noise = bytearray()
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                if len(self.buf) > 1:
                    noise.extend(self.buf[:-1])
                    del self.buf[:-1]
                break
            if start > 0:
                noise.extend(self.buf[:start])
                del self.buf[:start]
            if len(self.buf) < HEADER_LEN:
                break
            ln = self.buf[7]
            if self.buf[2] != VERSION or ln > MAX_PAYLOAD:
                noise.append(self.buf[0])
                del self.buf[0]
                continue
            total = FRAME_OVERHEAD + ln
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if frame[-1] != TAIL or crc8(frame[2 : HEADER_LEN + ln]) != frame[HEADER_LEN + ln]:
                noise.append(self.buf[0])
                del self.buf[0]
                continue
            packets.append(
                {
                    "type": frame[3],
                    "dev": frame[4],
                    "cmd": frame[5],
                    "seq": frame[6],
                    "payload": frame[HEADER_LEN : HEADER_LEN + ln],
                }
            )
            del self.buf[:total]
        return packets, bytes(noise)
