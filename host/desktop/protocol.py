"""STM32 双车 v1 串口协议的 Python 实现。

================================================================================
一、帧格式（多字节字段均为大端；总长 = 10 + LEN，LEN ≤ 32）
================================================================================
偏移      长度   字段       取值 / 说明
0         1      SYNC0      0xAA
1         1      SYNC1      0x55
2         1      VER        0x01
3         1      TYPE       0x01 REQ / 0x02 RSP / 0x03 EVT
4         1      DEV        0x00 System / 0x01 Chassis / 0x02 Steering /
                           0x03 Sonar / 0x04 Line / 0x05 IMU
5         1      CMD        设备内命令号
6         1      SEQ        请求/应答配对，0..255
7         1      LEN        载荷长度 0..32
8         LEN    PAYLOAD    命令参数或遥测
8+LEN     1      CRC8       CRC-8/ATM，覆盖 VER..PAYLOAD
9+LEN     1      TAIL       0xED
--------------------------------------------------------------------------------
最小帧 10 字节，最大帧 42 字节。CRC 参数：poly=0x07、init=0x00、
不反射、无输出异或。校验通过示例：crc8(b"123456789") == 0xF4。

二、命令总表（TYPE=REQ；RSP 载荷首字节为结果码）
--------------------------------------------------------------------------------
System (DEV=0x00):
  0x00 Stop / 0x01 Ping / 0x02 GetStatus / 0x10 SetMode /
  0x11 SetReady / 0x12 SetTelemetry / 0xFF Reset
Chassis (DEV=0x01):
  0x00 Stop / 0x01 SetDrive(i8,i8) / 0x02 SetWheel(i8,i8) /
  0x03 SetPID(3×i16) / 0x04 SetLevel(u8) / 0x05 SetSpeedPID(3×i16) /
  0x06 SetClosedLoop(u8) / 0x07 SetMaxPulses(u16,u16)
Steering (DEV=0x02):
  0x01 SetAngle(u8 angle) / 0x02 SetPulse(u16 us) / 0x03 Center（无载荷）
Sonar (DEV=0x03): 0x01 Read / 0x02 SetServoAngle(u8 angle)
Line (DEV=0x04): 0x01 Read
IMU (DEV=0x05): 0x01 ReadYaw / 0x02 ResetYaw
事件 (TYPE=EVT, DEV=0x00)：0x20 Telemetry（16B），0x21..0x23 预留。

三、遥测载荷（16 字节，>BBbbHHHhhh）
--------------------------------------------------------------------------------
偏移   类型   字段              说明
0      u8     mode             0 RC / 1 AutoLine / 2 AutoAvoid / 3 Offboard
1      u8     flags            bit0 armed, bit1 ps2, bit2 avoiding,
                              bit3 obstacle, bit4 imu, bit5 line,
                              bit6 link, bit7 failsafe
2      i8     throttle         -100..100
3      i8     turn             -100..100
4..5   u16    distance_mm      0xFFFF 无效
6..7   u16    ir_mask          bit0 左红外，bit1 右红外
8..9   u16    line_mask     bit0..4 五路循迹
10..11 i16    yaw_centideg     0.01°
12..13 i16    speed_l          counts/s（50ms 增量×20）
14..15 i16    speed_r          counts/s（50ms 增量×20）

四、真实金帧
--------------------------------------------------------------------------------
Ping 请求：       AA 55 01 01 00 01 2A 00 0C ED
Ping 成功应答：   AA 55 01 02 00 01 01 01 00 E5 ED
进入 Offboard：   AA 55 01 01 00 10 02 01 03 5B ED
SetDrive(50,20)： AA 55 01 01 01 01 03 02 32 14 D4 ED

五、Parser 行为
--------------------------------------------------------------------------------
feed() 可处理任意分片/粘包/噪声；VER、LEN、CRC、TAIL 任一失败时丢 1 字节
重新寻找同步头（resync），不会死锁。遥测字段顺序必须与 Go 侧
pkg/protocol.Telemetry 完全一致；修改协议时同步 Go、Python、CLI 和文档。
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
DEV_LINE = 0x04
DEV_IMU = 0x05

# 系统命令
CMD_SYSTEM_STOP = 0x00
CMD_SYSTEM_PING = 0x01
CMD_SYSTEM_STATUS = 0x02
CMD_SYSTEM_SET_MODE = 0x10
CMD_SYSTEM_SET_READY = 0x11
CMD_SYSTEM_SET_TELEMETRY = 0x12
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
CMD_CHASSIS_SET_HEADING_PI = 0x08

# 舵机命令
CMD_STEERING_SET_ANGLE = 0x01
CMD_STEERING_SET_PULSE = 0x02
CMD_STEERING_CENTER = 0x03
CMD_STEERING_SET_GIMBAL = 0x04  # payload: [pitch u8, yaw u8] (0..180)

# 超声波命令
CMD_SONAR_READ = 0x01
CMD_SONAR_SET_SERVO_ANGLE = 0x02

# 循迹命令
CMD_LINE_READ = 0x01

# IMU 命令
CMD_IMU_READ_YAW = 0x01
CMD_IMU_RESET_YAW = 0x02

# 事件号
EVT_TELEMETRY = 0x20
EVT_OBSTACLE = 0x21
EVT_MODE_CHANGED = 0x22
EVT_ERROR = 0x23

# 运行模式枚举（与 pkg/protocol/enums.go 与 schema.json 严格一致）
MODE_RC = 0
MODE_AUTO_LINE = 1
MODE_AUTO_AVOID = 2
MODE_OFFBOARD = 3

MODE_NAMES = {
    MODE_RC: "RC",
    MODE_AUTO_LINE: "AutoLine",
    MODE_AUTO_AVOID: "AutoAvoid",
    MODE_OFFBOARD: "Offboard",
}

# 遥测 flags 位定义（与 pkg/protocol/enums.go 与 schema.json 严格一致）。
# FLAG_PS2/FLAG_IMU/FLAG_READY/FLAG_ERROR 为历史兼容别名。
FLAG_ARMED = 1 << 0
FLAG_PS2_OK = 1 << 1
FLAG_AVOIDING = 1 << 2
FLAG_OBSTACLE = 1 << 3
FLAG_IMU_OK = 1 << 4
FLAG_LINE_ACTIVE = 1 << 5
FLAG_LINK = 1 << 6
FLAG_FAILSAFE = 1 << 7
FLAG_PS2 = FLAG_PS2_OK
FLAG_IMU = FLAG_IMU_OK
FLAG_READY = FLAG_ARMED
FLAG_ERROR = FLAG_FAILSAFE

# 响应 result 码，位于 RSP 负载首字节（数值与 pkg/protocol 一致）。
RESULT_OK = 0
RESULT_BAD_FRAME = 1
RESULT_UNKNOWN_CMD = 2
RESULT_BAD_PARAM = 3
RESULT_BUSY = 4
RESULT_NOT_ARMED = 5
RESULT_UNSUPPORTED = 6
# 旧名兼容别名；固件返回 5 时表示未武装，6 表示该车/版本不支持。
RESULT_BAD_CMD = RESULT_UNKNOWN_CMD
RESULT_BAD_ARG = RESULT_BAD_PARAM
RESULT_NOT_READY = RESULT_NOT_ARMED

RESULT_NAMES = {
    RESULT_OK: "OK",
    RESULT_BAD_FRAME: "BAD_FRAME",
    RESULT_UNKNOWN_CMD: "UNKNOWN_CMD",
    RESULT_BAD_PARAM: "BAD_PARAM",
    RESULT_BUSY: "BUSY",
    RESULT_NOT_ARMED: "NOT_ARMED",
    RESULT_UNSUPPORTED: "UNSUPPORTED",
}

TELEMETRY_V1_LEN = 16
TELEMETRY_LEN = 24
ANGLE_INVALID = 0xFF

FLAG2_CLOSED_LOOP = 1 << 0
FLAG2_STALL = 1 << 1
FLAG2_HAS_GIMBAL_YAW = 1 << 2

# 故障锁存原因枚举（与 pkg/protocol/enums.go 与 schema.json 严格一致）
FAILSAFE_NONE = 0
FAILSAFE_DISARMED = 1
FAILSAFE_PS2_LOST = 2
FAILSAFE_LINK_LOST = 3
FAILSAFE_MODE_CHANGE = 4
FAILSAFE_PROTOCOL = 5
FAILSAFE_STALL = 6

FAILSAFE_REASON_NAMES = {
    FAILSAFE_NONE: "NONE",
    FAILSAFE_DISARMED: "DISARMED",
    FAILSAFE_PS2_LOST: "PS2_LOST",
    FAILSAFE_LINK_LOST: "LINK_LOST",
    FAILSAFE_MODE_CHANGE: "MODE_CHANGE",
    FAILSAFE_PROTOCOL: "PROTOCOL",
    FAILSAFE_STALL: "STALL",
}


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


def encode_telemetry_payload(
    mode,
    flags,
    throttle,
    turn,
    dist,
    ir,
    line,
    yaw,
    speed_l,
    speed_r,
    failsafe_reason=0,
    level=0,
    flags2=0,
    pwm_l=0,
    pwm_r=0,
    pitch_deg=ANGLE_INVALID,
    yaw_deg=ANGLE_INVALID,
    sonar_deg=ANGLE_INVALID,
    v1_only=False,
):
    """打包大端遥测载荷：默认 24 字节完整遥测（v1_only=True 时输出旧版 16 字节）。"""
    base = struct.pack(">BBbbHHHhhh", mode, flags, throttle, turn, dist, ir, line, yaw, speed_l, speed_r)
    if v1_only:
        return base
    ext = struct.pack(
        ">BBBbbBBB",
        failsafe_reason & 0xFF,
        level & 0xFF,
        flags2 & 0xFF,
        pwm_l,
        pwm_r,
        pitch_deg & 0xFF,
        yaw_deg & 0xFF,
        sonar_deg & 0xFF,
    )
    return base + ext


def decode_telemetry(payload: bytes):
    """解析遥测载荷，兼容旧固件 16 字节（v1）与当前 24 字节完整遥测。"""
    if len(payload) not in (TELEMETRY_V1_LEN, TELEMETRY_LEN):
        return None
    mode, flags, throttle, turn, dist, ir, line, yaw, speed_l, speed_r = struct.unpack_from(
        ">BBbbHHHhhh", payload, 0
    )
    out = {
        "mode": mode,
        "flags": flags,
        "throttle": throttle,
        "turn": turn,
        "distance": dist,
        "ir": ir,
        "line": line,
        "yaw": yaw,
        "speed_l": speed_l,
        "speed_r": speed_r,
        "has_ext": False,
        "failsafe_reason": 0,
        "level": 0,
        "flags2": 0,
        "pwm_l": 0,
        "pwm_r": 0,
        "pitch_deg": ANGLE_INVALID,
        "yaw_deg": ANGLE_INVALID,
        "sonar_deg": ANGLE_INVALID,
    }
    if len(payload) == TELEMETRY_LEN:
        fs_reason, level, flags2, pwm_l, pwm_r, pitch_deg, yaw_deg, sonar_deg = struct.unpack_from(
            ">BBBbbBBB", payload, TELEMETRY_V1_LEN
        )
        out.update(
            {
                "has_ext": True,
                "failsafe_reason": fs_reason,
                "level": level,
                "flags2": flags2,
                "pwm_l": pwm_l,
                "pwm_r": pwm_r,
                "pitch_deg": pitch_deg,
                "yaw_deg": yaw_deg,
                "sonar_deg": sonar_deg,
            }
        )
    return out


class Parser:
    """流式帧解析器：缓存字节流，返回所有校验通过的完整帧。

    feed() 可处理任意分片；遇到噪声时滑动窗口重新寻找同步头，
    版本/长度/CRC/尾字节任一校验失败时丢弃 1 字节后继续解析（resync）。
    feed_ex() 额外返回被跳过的非协议字节，供上位机原样打日志。
    """

    def __init__(self):
        # 未消费的字节缓冲区，跨 feed 调用保留，用于拼接半帧。
        self.buf = bytearray()

    def feed(self, data: bytes):
        """追加数据并解析出当前所有完整且校验通过的帧，返回包字典列表。"""
        packets, _noise = self.feed_ex(data)
        return packets

    def feed_ex(self, data: bytes) -> tuple[list, bytes]:
        """与 feed 相同，但同时返回本轮被跳过的非协议字节（噪声/调试打印）。"""
        self.buf.extend(data)
        packets = []
        noise = bytearray()
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                # 没有同步头：只保留最后 1 字节，它可能是下一帧 SYNC 的前半。
                if len(self.buf) > 1:
                    noise.extend(self.buf[:-1])
                    del self.buf[:-1]
                break
            if start > 0:
                # 同步头之前的字节交给上层原样输出（固件 UART 日志等）。
                noise.extend(self.buf[:start])
                del self.buf[:start]
            if len(self.buf) < 8:
                # 头部（SYNC..LEN）尚未收全，等待后续数据。
                break
            ln = self.buf[7]
            total = FRAME_OVERHEAD + ln
            if ln > MAX_PAYLOAD:
                # 长度非法：当前同步头不可信，丢 1 字节后重新同步。
                noise.append(self.buf[0])
                del self.buf[0]
                continue
            if len(self.buf) < total:
                # 负载/CRC/尾字节尚未收全，等待后续数据。
                break
            frame = bytes(self.buf[:total])
            if frame[2] != VER or frame[-1] != TAIL or crc8(frame[2:8 + ln]) != frame[8 + ln]:
                # 版本、CRC 或尾字节校验失败：丢 1 字节后重新同步。
                noise.append(self.buf[0])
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
        return packets, bytes(noise)
