"""Python mirror of pkg/protocol (frame codec + telemetry).

Frame layout (all multi-byte payload values are big-endian):

    offset  field    size
    0       SYNC0    1     0xAA
    1       SYNC1    1     0x55
    2       VER      1     0x01
    3       TYPE     1     0x01 request, 0x02 response, 0x03 event
    4       DEV      1
    5       CMD      1
    6       SEQ      1
    7       LEN      1     payload length 0..32
    8..     PAYLOAD  LEN
    N+1     CRC8     1     polynomial 0x07, init 0, over VER..PAYLOAD
    N+2     TAIL     1     0xED

Golden reference: request System.Ping, seq 0x2A ->
    AA 55 01 01 00 01 2A 00 0C ED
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

# Device types.
DEV_SYSTEM = 0x00
DEV_CHASSIS = 0x01
DEV_STEERING = 0x02
DEV_SONAR = 0x03
DEV_TRACKER = 0x04
DEV_IMU = 0x05

# System commands.
CMD_SYSTEM_STOP = 0x00
CMD_SYSTEM_PING = 0x01
CMD_SYSTEM_STATUS = 0x02
CMD_SYSTEM_SET_MODE = 0x10
CMD_SYSTEM_SET_READY = 0x11
CMD_SYSTEM_SET_TELEMETRY = 0x12
CMD_SYSTEM_RESET = 0xFF

# Chassis commands.
CMD_CHASSIS_STOP = 0x00
CMD_CHASSIS_DRIVE = 0x01
CMD_CHASSIS_WHEEL = 0x02
CMD_CHASSIS_SET_PID = 0x03
CMD_CHASSIS_SET_LEVEL = 0x04

# Steering commands.
CMD_STEERING_ANGLE = 0x01
CMD_STEERING_PULSE = 0x02  # payload u16, MICROSECONDS
CMD_STEERING_CENTER = 0x03

# Sonar / tracker / IMU commands.
CMD_SONAR_READ = 0x01
CMD_SONAR_SET_SERVO = 0x02
CMD_TRACKER_READ = 0x01
CMD_IMU_READ_YAW = 0x01
CMD_IMU_RESET_YAW = 0x02

# Events.
CMD_EVT_TELEMETRY = 0x20
CMD_EVT_OBSTACLE = 0x21
CMD_EVT_MODE_CHANGED = 0x22
CMD_EVT_ERROR = 0x23

# Result codes (first payload byte of a response).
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

# Modes (mirror firmware/internal/control.Mode).
MODE_MANUAL = 0
MODE_TRACKER = 1
MODE_AUTO = 2
MODE_LINK = 3

MODE_NAMES = {
    MODE_MANUAL: "manual",
    MODE_TRACKER: "tracker",
    MODE_AUTO: "auto",
    MODE_LINK: "link",
}


def crc8(data: bytes) -> int:
    """CRC-8, polynomial 0x07, initial value 0 (same as pkg/protocol)."""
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
    """One protocol frame. ``payload`` is bytes of length 0..32."""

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
    """Encode one frame. Raises ValueError when the payload is too long."""
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload longer than %d bytes" % MAX_PAYLOAD)
    body = bytes([VERSION, typ, dev, cmd, seq, len(payload)]) + payload
    return bytes([SYNC0, SYNC1]) + body + bytes([crc8(body), TAIL])


def decode_frame(data: bytes) -> Tuple[Optional[Frame], int]:
    """Scan *data* for one valid frame.

    Returns ``(frame, consumed)`` on success. On failure returns
    ``(None, keep_from)`` where ``keep_from`` is the offset of a partial frame
    that may complete with more bytes; all bytes before it are garbage and may
    be discarded. When the whole buffer is garbage ``keep_from == len(data)``.
    A buffer that ends in a lone ``SYNC0`` keeps that byte (``len(data) - 1``)
    because it may be the start of a frame split across reads, matching the
    Go decoder's re-sync state.
    """
    buf = bytes(data)
    n = len(buf)
    i = 0
    while True:
        start = buf.find(bytes([SYNC0, SYNC1]), i)
        if start < 0:
            if n and buf[-1] == SYNC0:
                return None, n - 1  # lone SYNC0 may start the next frame
            return None, n
        if n - start < 8:
            return None, start  # truncated header
        ver, typ, dev, cmd, seq, length = buf[start + 2 : start + 8]
        if ver != VERSION or length > MAX_PAYLOAD:
            i = start + 1
            continue
        total = 8 + length + 2
        if n - start < total:
            return None, start  # truncated body
        body = buf[start + 2 : start + 8 + length]
        if buf[start + 8 + length] != crc8(body) or buf[start + total - 1] != TAIL:
            i = start + 1
            continue
        payload = buf[start + 8 : start + 8 + length]
        return Frame(typ, dev, cmd, seq, payload), start + total


class Decoder:
    """Incremental byte-stream decoder; feed() returns every complete frame."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data: bytes) -> List[Frame]:
        self._buf.extend(data)
        frames = []
        while True:
            frame, used = decode_frame(self._buf)
            if frame is None:
                if used:
                    del self._buf[:used]
                break
            frames.append(frame)
            del self._buf[:used]
        return frames


@dataclass
class Telemetry:
    """16-byte System.Telemetry event payload (see pkg/protocol/telemetry.go)."""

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
        if len(payload) != cls.TELEMETRY_LEN:
            raise ValueError("telemetry payload must be 16 bytes")
        fields = struct.unpack(">BBbbHHHhhh", payload)
        return cls(*fields)

    def to_frame(self, seq: int = 0) -> "Frame":
        return Frame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, seq, self.to_payload())

    def to_bytes(self, seq: int = 0) -> bytes:
        return self.to_frame(seq).to_bytes()

    # Flag helpers (bits 0..7).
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
    """Encode a telemetry event frame."""
    return tel.to_bytes(seq)


def decode_telemetry(frame) -> Optional[Telemetry]:
    """Parse a telemetry event Frame (or raw bytes). Returns None on mismatch."""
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


def result_name(code: int) -> str:
    return RESULT_NAMES.get(code, "UNKNOWN(%d)" % code)
