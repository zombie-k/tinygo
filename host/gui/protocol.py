import struct

SYNC = b"\xAA\x55"
VER = 0x01
TAIL = 0xED
MAX_PAYLOAD = 32
FRAME_OVERHEAD = 10
MAX_FRAME = FRAME_OVERHEAD + MAX_PAYLOAD

TYPE_REQ = 0x01
TYPE_RSP = 0x02
TYPE_EVT = 0x03

DEV_SYSTEM = 0x00
DEV_CHASSIS = 0x01
DEV_STEERING = 0x02
DEV_SONAR = 0x03
DEV_TRACKER = 0x04
DEV_IMU = 0x05

CMD_SYSTEM_STOP = 0x00
CMD_SYSTEM_PING = 0x01
CMD_SYSTEM_STATUS = 0x02
CMD_SYSTEM_SET_MODE = 0x10
CMD_SYSTEM_SET_TELEMETRY = 0x11
CMD_SYSTEM_SET_READY = 0x12
CMD_SYSTEM_RESET = 0xFF

CMD_CHASSIS_STOP = 0x00
CMD_CHASSIS_SET_DRIVE = 0x01
CMD_CHASSIS_SET_WHEEL = 0x02
CMD_CHASSIS_SET_PID = 0x03
CMD_CHASSIS_SET_LEVEL = 0x04
CMD_CHASSIS_SET_SPEED_PID = 0x05
CMD_CHASSIS_SET_CLOSED_LOOP = 0x06
CMD_CHASSIS_SET_MAX_PULSES = 0x07

CMD_STEERING_SET_ANGLE = 0x01
CMD_STEERING_SET_PULSE = 0x02
CMD_STEERING_CENTER = 0x03

CMD_SONAR_READ = 0x01
CMD_SONAR_SET_SERVO_ANGLE = 0x02

CMD_TRACKER_READ = 0x01

CMD_IMU_READ_YAW = 0x01
CMD_IMU_RESET_YAW = 0x02

EVT_TELEMETRY = 0x20
EVT_OBSTACLE = 0x21
EVT_MODE_CHANGED = 0x22
EVT_ERROR = 0x23

FLAG_READY = 1 << 0
FLAG_PS2 = 1 << 1
FLAG_AVOIDING = 1 << 2
FLAG_OBSTACLE = 1 << 3
FLAG_IMU = 1 << 4
FLAG_LINE_ACTIVE = 1 << 5
FLAG_LINK = 1 << 6
FLAG_ERROR = 1 << 7

RESULT_OK = 0
RESULT_BAD_FRAME = 1
RESULT_BAD_CMD = 2
RESULT_BAD_ARG = 3
RESULT_BUSY = 4
RESULT_NOT_READY = 5


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode_request(dev: int, cmd: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    body = bytes([VER, TYPE_REQ, dev, cmd, seq & 0xFF, len(payload)]) + payload
    return SYNC + body + bytes([crc8(body), TAIL])


def encode_telemetry_payload(mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r):
    return struct.pack(">BBbbHHHhhh", mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r)


def decode_telemetry(payload: bytes):
    if len(payload) < 16:
        return None
    mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r = struct.unpack(
        ">BBbbHHHhhh", payload[:16]
    )
    return {
        "mode": mode,
        "flags": flags,
        "throttle": throttle,
        "turn": turn,
        "distance": dist,
        "ir": ir,
        "tracker": tracker,
        "yaw": yaw,
        "speed_l": speed_l,
        "speed_r": speed_r,
    }


class Parser:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf.extend(data)
        packets = []
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if start > 0:
                del self.buf[:start]
            if len(self.buf) < 8:
                break
            ln = self.buf[7]
            total = FRAME_OVERHEAD + ln
            if ln > MAX_PAYLOAD:
                del self.buf[0]
                continue
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if frame[2] != VER or frame[-1] != TAIL or crc8(frame[2:8 + ln]) != frame[8 + ln]:
                del self.buf[0]
                continue
            packets.append(
                {
                    "type": frame[3],
                    "dev": frame[4],
                    "cmd": frame[5],
                    "seq": frame[6],
                    "payload": frame[8:8 + ln],
                }
            )
            del self.buf[:total]
        return packets
