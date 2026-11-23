"""host/gui/protocol.py 的单元测试（在仓库根目录运行）：

    python3 -m unittest discover -s host/gui -p 'test_*.py'

覆盖 CRC-8 标准向量、帧编码金标、解码器的拆分/噪声/重同步行为，以及
16 字节遥测载荷的布局与往返；断言值与 Go 端 pkg/protocol 的测试一致。
"""

import unittest

import protocol
from protocol import (
    CMD_EVT_TELEMETRY,
    CMD_SYSTEM_PING,
    DEV_SYSTEM,
    TYPE_EVT,
    TYPE_REQ,
    Decoder,
    Frame,
    Telemetry,
    crc8,
    decode_frame,
    decode_telemetry,
    encode_frame,
)

GOLDEN_PING = bytes.fromhex("AA 55 01 01 00 01 2A 00 0C ED")


class CRCTest(unittest.TestCase):
    """验证 CRC-8 标准向量与空输入。"""

    def test_golden_vector(self):
        # 标准 CRC-8/ATM 向量："123456789" -> 0xF4。
        self.assertEqual(crc8(b"123456789"), 0xF4)

    def test_empty(self):
        self.assertEqual(crc8(b""), 0x00)


class EncodeDecodeTest(unittest.TestCase):
    """验证编码金标、长度往返、坏帧重同步与任意拆分输入。"""

    def test_encode_golden_ping(self):
        encoded = encode_frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A)
        self.assertEqual(encoded, GOLDEN_PING)

    def test_frame_to_bytes_golden(self):
        frame = Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A)
        self.assertEqual(frame.to_bytes(), GOLDEN_PING)

    def test_decode_golden_ping(self):
        frame, consumed = decode_frame(GOLDEN_PING)
        self.assertIsNotNone(frame)
        self.assertEqual(consumed, len(GOLDEN_PING))
        self.assertEqual(frame.type, TYPE_REQ)
        self.assertEqual(frame.dev, DEV_SYSTEM)
        self.assertEqual(frame.cmd, CMD_SYSTEM_PING)
        self.assertEqual(frame.seq, 0x2A)
        self.assertEqual(frame.payload, b"")

    def test_round_trip_payload_and_lengths(self):
        # 0..MAX_PAYLOAD 全部长度编码后都能原样解回，整帧长度为 8+len+2。
        for length in range(protocol.MAX_PAYLOAD + 1):
            payload = bytes((i * 7 + 3) & 0xFF for i in range(length))
            frame = Frame(TYPE_REQ, protocol.DEV_CHASSIS, 0x01, length, payload)
            encoded = frame.to_bytes()
            self.assertEqual(len(encoded), 8 + length + 2)
            decoded, consumed = decode_frame(encoded)
            self.assertEqual(consumed, len(encoded))
            self.assertEqual(decoded, frame)

    def test_rejects_oversized_payload(self):
        # 超过 MAX_PAYLOAD 的载荷在编码阶段被拒绝。
        with self.assertRaises(ValueError):
            encode_frame(TYPE_REQ, DEV_SYSTEM, 0x01, 1, bytes(protocol.MAX_PAYLOAD + 1))

    def test_decoder_resyncs_after_bad_crc(self):
        # 坏 CRC 帧被丢弃，紧随其后的完整帧仍能解出。
        bad = bytearray(GOLDEN_PING)
        bad[-2] ^= 0xFF
        decoder = Decoder()
        frames = decoder.feed(bytes(bad) + GOLDEN_PING)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].cmd, CMD_SYSTEM_PING)
        self.assertEqual(frames[0].seq, 0x2A)

    def test_decoder_keeps_partial_frame(self):
        # 半帧输入先缓存，补齐后解出完整帧。
        decoder = Decoder()
        self.assertEqual(decoder.feed(GOLDEN_PING[:5]), [])
        frames = decoder.feed(GOLDEN_PING[5:])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0], Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A))

    def test_decoder_keeps_split_sync_byte(self):
        # 串口读取可能把 AA 55 同步对拆成两个数据块，解码器需保留半个同步头。
        decoder = Decoder()
        self.assertEqual(decoder.feed(GOLDEN_PING[:1]), [])
        frames = decoder.feed(GOLDEN_PING[1:])
        self.assertEqual(frames, [Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A)])

    def test_decoder_handles_doubled_sync0(self):
        # AA AA 55 仍是有效起始：多出的 AA 必须保留为下一个候选 SYNC0。
        doubled = b"\xAA" + GOLDEN_PING
        decoder = Decoder()
        self.assertEqual(decoder.feed(doubled[:2]), [])
        frames = decoder.feed(doubled[2:])
        self.assertEqual(frames, [Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A)])

    def test_decode_frame_keeps_trailing_sync0(self):
        # 返回的 consumed 指向尾部真正的孤立 SYNC0，而不吞掉 AA 55 中的 AA。
        self.assertEqual(decode_frame(b"\x00\xAA"), (None, 1))
        self.assertEqual(decode_frame(b"\x00\xAA\xAA"), (None, 2))
        self.assertEqual(decode_frame(b"\x00\x55"), (None, 2))
        self.assertEqual(decode_frame(b""), (None, 0))

    def test_decoder_skips_noise(self):
        # 噪声中夹带的完整帧仍能解出，其余字节被跳过。
        decoder = Decoder()
        noise = bytes.fromhex("00 FF AA 13 55 AA AA 55 02 99 AA")
        frames = decoder.feed(noise + GOLDEN_PING)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].cmd, CMD_SYSTEM_PING)


class TelemetryTest(unittest.TestCase):
    """验证 16 字节遥测载荷的布局、往返与标志位辅助属性。"""

    # 取值与 Go 端 pkg/protocol 的 TestTelemetryGoldenLayout 相同。
    GOLDEN_PAYLOAD = bytes.fromhex("02 05 28 EC 04 D2 00 03 00 1F DC D8 00 64 FF 9C")

    def telemetry(self):
        return Telemetry(
            mode=2,
            flags=0x05,
            throttle=40,
            turn=-20,
            distance_mm=1234,
            ir_mask=3,
            line_mask=0x1F,
            yaw_centi=-9000,
            enc_l=100,
            enc_r=-100,
        )

    def test_payload_golden_layout(self):
        # 大端序字段与有符号补码必须逐字节匹配金标载荷。
        self.assertEqual(self.telemetry().to_payload(), self.GOLDEN_PAYLOAD)

    def test_round_trip(self):
        # 编码成事件帧再解回，类型/设备/命令/seq 与全部字段保持一致。
        tel = self.telemetry()
        frame_bytes = tel.to_bytes(seq=7)
        frame, _ = decode_frame(frame_bytes)
        self.assertIsNotNone(frame)
        self.assertEqual(frame.type, TYPE_EVT)
        self.assertEqual(frame.dev, DEV_SYSTEM)
        self.assertEqual(frame.cmd, CMD_EVT_TELEMETRY)
        self.assertEqual(frame.seq, 7)
        decoded = decode_telemetry(frame)
        self.assertEqual(decoded, tel)

    def test_decode_from_bytes(self):
        # 直接从字节流解码与先解帧再解遥测等价。
        tel = self.telemetry()
        self.assertEqual(decode_telemetry(tel.to_bytes()), tel)

    def test_rejects_wrong_length_or_kind(self):
        # 长度不是 16 或不是 TypeEvt/遥测命令的帧都拒绝解析。
        wrong = Frame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, 1, b"\x00" * 15)
        self.assertIsNone(decode_telemetry(wrong))
        other = Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 1, b"")
        self.assertIsNone(decode_telemetry(other))

    def test_flag_helpers(self):
        # bit0=armed、bit6=Link、bit1=PS2；距离 0xFFFF 表示无效。
        tel = Telemetry(flags=0b01000001, distance_mm=0xFFFF)
        self.assertTrue(tel.armed)
        self.assertTrue(tel.link)
        self.assertFalse(tel.ps2)
        self.assertFalse(tel.distance_valid)


if __name__ == "__main__":
    unittest.main()


class SpeedLoopPayloadTest(unittest.TestCase):
    """锁定编码器速度环三条命令的 Python 载荷布局（与 Go comm 层一致）。"""

    def test_speed_pid_payload(self):
        self.assertEqual(protocol.speed_pid_payload(500, 800, 0),
                         bytes.fromhex("01 F4 03 20 00 00"))

    def test_speed_pid_rejects_out_of_range(self):
        for args in ((-1, 0, 0), (0, 10001, 0), (0, 0, 32767)):
            with self.assertRaises(ValueError):
                protocol.speed_pid_payload(*args)

    def test_closed_loop_payload(self):
        self.assertEqual(protocol.closed_loop_payload(True), b"\x01")
        self.assertEqual(protocol.closed_loop_payload(False), b"\x00")

    def test_max_pulses_payload(self):
        self.assertEqual(protocol.max_pulses_payload(400, 380),
                         bytes.fromhex("01 90 01 7C"))

    def test_max_pulses_rejects_zero_and_overflow(self):
        for args in ((0, 370), (370, 0), (370, 65536)):
            with self.assertRaises(ValueError):
                protocol.max_pulses_payload(*args)
