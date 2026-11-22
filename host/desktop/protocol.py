"""STM32 小车串口通信协议的 Python 实现。

帧格式（多字节字段均为大端），总开销 FRAME_OVERHEAD = 10 字节::

    AA 55 | VER | TYPE | DEV | CMD | SEQ | LEN | PAYLOAD[LEN] | CRC | ED

    - AA 55    : 同步头 SYNC
    - VER      : 协议版本，固定 0x01
    - TYPE     : 0x01=请求 REQ，0x02=响应 RSP，0x03=事件 EVT
    - DEV/CMD  : 设备号与命令号
    - SEQ      : 请求/响应配对序号（uint8）
    - LEN      : 负载长度，最大 MAX_PAYLOAD = 32
    - CRC      : CRC-8/ATM，覆盖 VER..PAYLOAD（不含同步头与尾字节）
    - ED       : 尾字节 TAIL

单帧最长 MAX_FRAME = 10 + 32 = 42 字节。
Parser 负责流式拆帧，可处理任意分片、噪声字节以及坏帧后的重新同步。
"""
import struct

# 帧格式常量
SYNC = b"\xAA\x55"
VER = 0x01
TAIL = 0xED
MAX_PAYLOAD = 32
FRAME_OVERHEAD = 10
MAX_FRAME = FRAME_OVERHEAD + MAX_PAYLOAD

# 帧类型
TYPE_REQ = 0x01
TYPE_RSP = 0x02
TYPE_EVT = 0x03

# 设备号
DEV_SYSTEM = 0x00
DEV_CHASSIS = 0x01
DEV_STEERING = 0x02
DEV_SONAR = 0x03
DEV_TRACKER = 0x04
DEV_IMU = 0x05

# 系统命令
CMD_SYSTEM_STOP = 0x00
CMD_SYSTEM_PING = 0x01
CMD_SYSTEM_STATUS = 0x02
CMD_SYSTEM_SET_MODE = 0x10
CMD_SYSTEM_SET_TELEMETRY = 0x11
CMD_SYSTEM_SET_READY = 0x12
CMD_SYSTEM_RESET = 0xFF

# 底盘命令（0x05..0x07 为编码器闭环相关）
CMD_CHASSIS_STOP = 0x00
CMD_CHASSIS_SET_DRIVE = 0x01
CMD_CHASSIS_SET_WHEEL = 0x02
CMD_CHASSIS_SET_PID = 0x03
CMD_CHASSIS_SET_LEVEL = 0x04
CMD_CHASSIS_SET_SPEED_PID = 0x05
CMD_CHASSIS_SET_CLOSED_LOOP = 0x06
CMD_CHASSIS_SET_MAX_PULSES = 0x07

# 舵机命令
CMD_STEERING_SET_ANGLE = 0x01
CMD_STEERING_SET_PULSE = 0x02
CMD_STEERING_CENTER = 0x03

# 超声波命令
CMD_SONAR_READ = 0x01
CMD_SONAR_SET_SERVO_ANGLE = 0x02

# 循迹命令
CMD_TRACKER_READ = 0x01

# IMU 命令
CMD_IMU_READ_YAW = 0x01
CMD_IMU_RESET_YAW = 0x02

# 事件号
EVT_TELEMETRY = 0x20
EVT_OBSTACLE = 0x21
EVT_MODE_CHANGED = 0x22
EVT_ERROR = 0x23

# 遥测 flags 位定义
FLAG_READY = 1 << 0
FLAG_PS2 = 1 << 1
FLAG_AVOIDING = 1 << 2
FLAG_OBSTACLE = 1 << 3
FLAG_IMU = 1 << 4
FLAG_LINE_ACTIVE = 1 << 5
FLAG_LINK = 1 << 6
FLAG_ERROR = 1 << 7

# 响应 result 码，位于 RSP 负载首字节
RESULT_OK = 0
RESULT_BAD_FRAME = 1
RESULT_BAD_CMD = 2
RESULT_BAD_ARG = 3
RESULT_BUSY = 4
RESULT_NOT_READY = 5


def crc8(data: bytes) -> int:
    """计算 CRC-8/ATM：多项式 0x07，初值 0，MSB 优先，无反射、无结果异或。"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode_request(dev: int, cmd: int, seq: int, payload: bytes = b"") -> bytes:
    """编码一条 REQ 帧；payload 超过 MAX_PAYLOAD 时抛出 ValueError。

    CRC 覆盖 VER 起至负载末尾（body），不含同步头 AA 55 和尾字节 ED。
    """
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    body = bytes([VER, TYPE_REQ, dev, cmd, seq & 0xFF, len(payload)]) + payload
    return SYNC + body + bytes([crc8(body), TAIL])


def encode_telemetry_payload(mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r):
    """按 >BBbbHHHhhh 打包 16 字节大端遥测载荷（供模拟器/测试侧生成数据）。"""
    return struct.pack(">BBbbHHHhhh", mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r)


def decode_telemetry(payload: bytes):
    """解析遥测载荷，长度不足 16 字节时返回 None。

    布局 >BBbbHHHhhh：
      mode/flags        uint8
      throttle/turn     int8（有符号，-100..100）
      distance/ir/tracker uint16
      yaw/speed_l/speed_r int16（有符号；yaw 单位为 0.01 度）
    """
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
    """流式帧解析器：缓存字节流，返回所有校验通过的完整帧。

    feed() 可处理任意分片；遇到噪声时滑动窗口重新寻找同步头，
    版本/长度/CRC/尾字节任一校验失败时丢弃 1 字节后继续解析（resync）。
    """

    def __init__(self):
        # 未消费的字节缓冲区，跨 feed 调用保留，用于拼接半帧。
        self.buf = bytearray()

    def feed(self, data: bytes):
        """追加数据并解析出当前所有完整且校验通过的帧，返回包字典列表。"""
        self.buf.extend(data)
        packets = []
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                # 没有同步头：只保留最后 1 字节，它可能是下一帧 SYNC 的前半。
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if start > 0:
                # 丢弃同步头之前的噪声字节。
                del self.buf[:start]
            if len(self.buf) < 8:
                # 头部（SYNC..LEN）尚未收全，等待后续数据。
                break
            ln = self.buf[7]
            total = FRAME_OVERHEAD + ln
            if ln > MAX_PAYLOAD:
                # 长度非法：当前同步头不可信，丢 1 字节后重新同步。
                del self.buf[0]
                continue
            if len(self.buf) < total:
                # 负载/CRC/尾字节尚未收全，等待后续数据。
                break
            frame = bytes(self.buf[:total])
            if frame[2] != VER or frame[-1] != TAIL or crc8(frame[2:8 + ln]) != frame[8 + ln]:
                # 版本、CRC 或尾字节校验失败：丢 1 字节后重新同步。
                del self.buf[0]
                continue
            # 校验通过：按帧头偏移拆出 type/dev/cmd/seq 与负载。
            packets.append(
                {
                    "type": frame[3],
                    "dev": frame[4],
                    "cmd": frame[5],
                    "seq": frame[6],
                    "payload": frame[8:8 + ln],
                }
            )
            # 消费掉整个帧，继续解析缓冲区中可能存在的后续帧。
            del self.buf[:total]
        return packets
