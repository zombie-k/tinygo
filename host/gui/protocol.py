"""pkg/protocol 的 Python 镜像：帧编解码 + 遥测解析。

帧布局（PAYLOAD 内部多字节字段一律大端序）：

    偏移      字段     长度  说明
    0         SYNC0    1     固定 0xAA
    1         SYNC1    1     固定 0x55
    2         VER      1     协议版本，当前 0x01
    3         TYPE     1     0x01 请求 / 0x02 响应 / 0x03 事件
    4         DEV      1     设备类型
    5         CMD      1     命令号
    6         SEQ      1     序号，响应/遥测原样回显
    7         LEN      1     PAYLOAD 长度 0..32
    8..       PAYLOAD  LEN   载荷
    8+LEN     CRC8     1     多项式 0x07、初值 0，覆盖 VER..PAYLOAD
    9+LEN     TAIL     1     固定 0xED

整帧上限 42 字节。任意 VER/LEN/CRC/TAIL 校验失败都会丢弃当前候选并从下一个
字节重新搜索 AA 55，噪声或截断流不会把解码器卡死。

Golden 参考：请求 System.Ping、seq 0x2A ->
    AA 55 01 01 00 01 2A 00 0C ED

本模块只做字节编解码，不含权限判断；命令是否生效由固件裁决（见 host/README.md
权限表）。与 Go 端 pkg/protocol 逐字节一致，金标断言在 test_protocol.py。
"""

from dataclasses import dataclass
import struct
from typing import List, Optional, Tuple

SYNC0 = 0xAA
SYNC1 = 0x55
VERSION = 0x01

TYPE_REQ = 0x01
TYPE_RSP = 0x02
TYPE_EVT = 0x03

TAIL = 0xED
MAX_PAYLOAD = 32
MAX_FRAME = 42  # 8 header + 32 payload + CRC + tail

# 设备类型（帧头 DEV 字段）。
DEV_SYSTEM = 0x00
DEV_CHASSIS = 0x01
DEV_STEERING = 0x02
DEV_SONAR = 0x03
DEV_LINE = 0x04
DEV_IMU = 0x05

# System 命令（DEV_SYSTEM）。
CMD_SYSTEM_STOP = 0x00
CMD_SYSTEM_PING = 0x01
CMD_SYSTEM_STATUS = 0x02
CMD_SYSTEM_SET_MODE = 0x10
CMD_SYSTEM_SET_READY = 0x11
CMD_SYSTEM_SET_TELEMETRY = 0x12
CMD_SYSTEM_RESET = 0xFF

# Chassis 命令（DEV_CHASSIS）。
CMD_CHASSIS_STOP = 0x00
CMD_CHASSIS_DRIVE = 0x01
CMD_CHASSIS_WHEEL = 0x02
CMD_CHASSIS_SET_PID = 0x03
CMD_CHASSIS_SET_LEVEL = 0x04
# 0x05..0x07 是编码器闭环速度环命令，权限均为“未武装或 Link”。
CMD_CHASSIS_SET_SPEED_PID = 0x05  # payload: >hhh，增益 ×1000
CMD_CHASSIS_SET_CLOSED_LOOP = 0x06  # payload: u8 0/1
CMD_CHASSIS_SET_MAX_PULSES = 0x07
CMD_CHASSIS_SET_HEADING_PI = 0x08  # payload: >HH，左右满速 50ms 脉冲数

# Steering 命令（DEV_STEERING）。
CMD_STEERING_ANGLE = 0x01
CMD_STEERING_PULSE = 0x02  # payload u16, MICROSECONDS
CMD_STEERING_CENTER = 0x03
CMD_STEERING_GIMBAL = 0x04  # payload: [pitch u8, yaw u8] (0..180)

# Sonar / line / IMU 命令。
CMD_SONAR_READ = 0x01
CMD_SONAR_SET_SERVO = 0x02
CMD_LINE_READ = 0x01
CMD_IMU_READ_YAW = 0x01
CMD_IMU_RESET_YAW = 0x02

# 事件（TYPE_EVT）。
CMD_EVT_TELEMETRY = 0x20
CMD_EVT_OBSTACLE = 0x21
CMD_EVT_MODE_CHANGED = 0x22
CMD_EVT_ERROR = 0x23

# 结果码（响应 PAYLOAD 首字节）。
RESULT_OK = 0
RESULT_BAD_FRAME = 1
RESULT_UNKNOWN_CMD = 2
RESULT_BAD_PARAM = 3
RESULT_BUSY = 4
RESULT_NOT_ARMED = 5
RESULT_UNSUPPORTED = 6

RESULT_NAMES = {
    RESULT_OK: "OK",
    RESULT_BAD_FRAME: "BAD_FRAME",
    RESULT_UNKNOWN_CMD: "UNKNOWN_CMD",
    RESULT_BAD_PARAM: "BAD_PARAM",
    RESULT_BUSY: "BUSY",
    RESULT_NOT_ARMED: "NOT_ARMED",
    RESULT_UNSUPPORTED: "UNSUPPORTED",
}

# 模式字节（镜像 firmware/internal/control.Mode）。
MODE_MANUAL = 0
MODE_LINE = 1
MODE_AUTO = 2
MODE_LINK = 3

MODE_NAMES = {
    MODE_MANUAL: "manual",
    MODE_LINE: "line",
    MODE_AUTO: "auto",
    MODE_LINK: "link",
}


def crc8(data: bytes) -> int:
    """计算 CRC-8：多项式 0x07、初值 0，与 pkg/protocol 相同。

    金标向量："123456789" -> 0xF4（CRC-8/ATM）。
    """
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


@dataclass(frozen=True)
class Frame:
    """一帧协议数据；``payload`` 长度 0..32 字节，超长或多字节字段越界时
    构造即抛 ValueError。不可变（frozen），可安全跨线程传递。
    """

    type: int
    dev: int
    cmd: int
    seq: int
    payload: bytes = b""

    def __post_init__(self):
        if len(self.payload) > MAX_PAYLOAD:
            raise ValueError("payload longer than %d bytes" % MAX_PAYLOAD)
        for name in ("type", "dev", "cmd", "seq"):
            value = getattr(self, name)
            if not 0 <= value <= 0xFF:
                raise ValueError("%s out of range: %r" % (name, value))

    @property
    def length(self) -> int:
        return len(self.payload)

    def to_bytes(self) -> bytes:
        return encode_frame(self.type, self.dev, self.cmd, self.seq, self.payload)


def encode_frame(typ: int, dev: int, cmd: int, seq: int, payload: bytes = b"") -> bytes:
    """编码一帧：SYNC + VER..PAYLOAD 的 CRC8 + TAIL；载荷超过 32 字节抛 ValueError。"""
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload longer than %d bytes" % MAX_PAYLOAD)
    body = bytes([VERSION, typ, dev, cmd, seq, len(payload)]) + payload
    return bytes([SYNC0, SYNC1]) + body + bytes([crc8(body), TAIL])


def decode_frame(data: bytes) -> Tuple[Optional[Frame], int]:
    """在 *data* 中扫描一帧完整且校验通过的协议帧。

    成功返回 ``(frame, consumed)``，``consumed`` 是本帧占用的字节数（之前
    的垃圾字节一并计入）。失败返回 ``(None, keep_from)``：``keep_from`` 是
    一个可能靠后续字节补全的半帧起点，之前的字节都是垃圾可丢弃；整段都是
    垃圾时 ``keep_from == len(data)``。

    若缓冲区以孤立的 ``SYNC0`` 结尾，则保留该字节（``len(data) - 1``），
    因为它可能是被串口分片拆开的下一帧开头，与 Go 解码器的重同步状态一致。
    """
    buf = bytes(data)
    n = len(buf)
    i = 0
    while True:
        start = buf.find(bytes([SYNC0, SYNC1]), i)
        if start < 0:
            # 没有同步头：若最后一个字节是孤立 SYNC0，保留它等下一次读取
            # 补上 SYNC1（AA/55 可能被拆到两次串口读中）。
            if n and buf[-1] == SYNC0:
                return None, n - 1
            return None, n
        if n - start < 8:
            return None, start  # 帧头还没收全，保留半帧
        ver, typ, dev, cmd, seq, length = buf[start + 2 : start + 8]
        if ver != VERSION or length > MAX_PAYLOAD:
            # 假同步头：只前进 1 字节，避免跳过紧跟在后面的真帧。
            i = start + 1
            continue
        total = 8 + length + 2
        if n - start < total:
            return None, start  # 载荷/CRC/尾还没收全
        body = buf[start + 2 : start + 8 + length]
        if buf[start + 8 + length] != crc8(body) or buf[start + total - 1] != TAIL:
            i = start + 1
            continue
        payload = buf[start + 8 : start + 8 + length]
        return Frame(typ, dev, cmd, seq, payload), start + total


class Decoder:
    """增量字节流解码器：串口分片直接喂给 feed()，内部缓冲未完成的半帧。

    每次返回本次能拼出的所有完整帧；AA/55 被拆到两次读取时仍能正确拼回。
    非线程安全，应由单个接收线程持有。
    """

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data: bytes) -> List[Frame]:
        """追加字节并尽量多地产出完整帧，随后只保留尚未完成的尾部。"""
        self._buf.extend(data)
        frames = []
        while True:
            frame, used = decode_frame(self._buf)
            if frame is None:
                # used 之前的字节确定是垃圾/已处理，丢弃；used 起是可能的半帧。
                if used:
                    del self._buf[:used]
                break
            frames.append(frame)
            del self._buf[:used]
        return frames


@dataclass
class Telemetry:
    """System.Telemetry 事件的 16 字节载荷（见 pkg/protocol/telemetry.go）。

    struct 格式 ``>BBbbHHHhhh``（大端），字段顺序与单位：

        mode         u8    当前模式（MODE_*）
        flags        u8    状态位，见下方 property
        throttle     i8    油门百分比
        turn         i8    转向百分比
        distance_mm  u16   距离 mm，0xFFFF 表示本次无效
        ir_mask      u16   红外位图
        line_mask    u16   循迹位图（低 5 位有效）
        yaw_centi    i16   yaw，单位 0.01 度
        enc_l        i16   左编码器速度，counts/s
        enc_r        i16   右编码器速度，counts/s

    flags 位：bit0 armed、bit1 ps2、bit2 避障中、bit3 有障碍、bit4 imu 有效、
    bit5 循迹见线、bit6 link、bit7 failsafe。
    """

    mode: int = 0
    flags: int = 0
    throttle: int = 0
    turn: int = 0
    distance_mm: int = 0xFFFF
    ir_mask: int = 0
    line_mask: int = 0
    yaw_centi: int = 0
    enc_l: int = 0
    enc_r: int = 0

    TELEMETRY_LEN = 16

    def to_payload(self) -> bytes:
        """按 ``>BBbbHHHhhh`` 打包成 16 字节载荷（大端）。"""
        return struct.pack(
            ">BBbbHHHhhh",
            self.mode,
            self.flags,
            self.throttle,
            self.turn,
            self.distance_mm,
            self.ir_mask,
            self.line_mask,
            self.yaw_centi,
            self.enc_l,
            self.enc_r,
        )

    @classmethod
    def from_payload(cls, payload: bytes) -> "Telemetry":
        """解析 16 字节载荷；长度不符抛 ValueError，避免错位数据被当成遥测。"""
        if len(payload) != cls.TELEMETRY_LEN:
            raise ValueError("telemetry payload must be 16 bytes")
        fields = struct.unpack(">BBbbHHHhhh", payload)
        return cls(*fields)

    def to_frame(self, seq: int = 0) -> "Frame":
        """包装成 TypeEvt / DevSystem / CmdEvtTelemetry 事件帧。"""
        return Frame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, seq, self.to_payload())

    def to_bytes(self, seq: int = 0) -> bytes:
        return self.to_frame(seq).to_bytes()

    # flags 位查询辅助（bit0..bit7，与固件定义一致）。
    @property
    def armed(self) -> bool:
        return bool(self.flags & 1 << 0)

    @property
    def ps2(self) -> bool:
        return bool(self.flags & 1 << 1)

    @property
    def avoiding(self) -> bool:
        return bool(self.flags & 1 << 2)

    @property
    def obstacle(self) -> bool:
        return bool(self.flags & 1 << 3)

    @property
    def imu_ok(self) -> bool:
        return bool(self.flags & 1 << 4)

    @property
    def line_active(self) -> bool:
        return bool(self.flags & 1 << 5)

    @property
    def link(self) -> bool:
        return bool(self.flags & 1 << 6)

    @property
    def failsafe(self) -> bool:
        return bool(self.flags & 1 << 7)

    @property
    def distance_valid(self) -> bool:
        return self.distance_mm != 0xFFFF


def encode_telemetry(tel: Telemetry, seq: int = 0) -> bytes:
    """把遥测对象编码成完整的遥测事件帧字节。"""
    return tel.to_bytes(seq)


def decode_telemetry(frame) -> Optional[Telemetry]:
    """解析遥测事件 Frame（也接受原始字节）。类型/设备/命令/长度任一不符
    返回 None。
    """
    if isinstance(frame, (bytes, bytearray, memoryview)):
        frame, _ = decode_frame(bytes(frame))
        if frame is None:
            return None
    if (
        frame.type != TYPE_EVT
        or frame.dev != DEV_SYSTEM
        or frame.cmd != CMD_EVT_TELEMETRY
        or len(frame.payload) != Telemetry.TELEMETRY_LEN
    ):
        return None
    return Telemetry.from_payload(frame.payload)


def speed_pid_payload(kp: int, ki: int, kd: int) -> bytes:
    """构造速度环 SetSpeedPID 载荷：>hhh，三个增益均 ×1000 且 0..10000。"""
    for name, value in (("kp", kp), ("ki", ki), ("kd", kd)):
        if not 0 <= value <= 10000:
            raise ValueError("%s out of range 0..10000: %d" % (name, value))
    return struct.pack(">hhh", kp, ki, kd)


def closed_loop_payload(enabled: bool) -> bytes:
    """构造 SetClosedLoop 载荷：1=闭环，0=开环直通。"""
    return bytes([1 if enabled else 0])


def max_pulses_payload(left: int, right: int) -> bytes:
    """构造 SetMaxPulses 载荷：两个 u16 大端，满速 50ms 脉冲数必须 >0。"""
    for name, value in (("left", left), ("right", right)):
        if not 1 <= value <= 0xFFFF:
            raise ValueError("%s out of range 1..65535: %d" % (name, value))
    return struct.pack(">HH", left, right)


def result_name(code: int) -> str:
    """把结果码转成固件定义的名称；未知码渲染成 UNKNOWN(n)。"""
    return RESULT_NAMES.get(code, "UNKNOWN(%d)" % code)
