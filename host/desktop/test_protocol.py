"""host/desktop/protocol.py 的单元测试（无需串口/显示器）。

运行：
    python3 -m unittest discover -s host/desktop -p 'test_*.py'

这些用例锁定 tinygo-claude 固件的命令编号、Steering 无通道载荷与
16 字节遥测布局，防止从其他分支复制上位机时把 SetReady/SetTelemetry
或舵机通道字节再次带错。
"""

import unittest

import protocol as proto


class ProtocolTest(unittest.TestCase):
    def test_crc_golden(self):
        self.assertEqual(proto.crc8(b"123456789"), 0xF4)

    def test_ping_golden(self):
        frame = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A)
        self.assertEqual(frame.hex(" ").upper(),
                         "AA 55 01 01 00 01 2A 00 0C ED")

    def test_command_numbers_match_firmware(self):
        # tinygo-claude: SetReady=0x11、SetTelemetry=0x12；不要与旧分支互换。
        self.assertEqual(proto.CMD_SYSTEM_SET_READY, 0x11)
        self.assertEqual(proto.CMD_SYSTEM_SET_TELEMETRY, 0x12)
        self.assertEqual(proto.CMD_CHASSIS_SET_SPEED_PID, 0x05)
        self.assertEqual(proto.CMD_CHASSIS_SET_CLOSED_LOOP, 0x06)
        self.assertEqual(proto.CMD_CHASSIS_SET_MAX_PULSES, 0x07)
        self.assertEqual(proto.CMD_CHASSIS_SET_STEER, 0x09)
        self.assertEqual(proto.FLAG2_STEER_ACKERMANN, 0x08)
        self.assertEqual(proto.CAP_STEER_SERVO, 1)
        self.assertEqual(proto.CAP_OFFBOARD, 256)
        self.assertEqual(proto.RESULT_UNSUPPORTED, 6)

    def test_steering_payload_has_no_channel_byte(self):
        # 本固件的 Steering.SetAngle 载荷只有 1 字节角度，固定 ch0。
        frame = proto.encode_request(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, 1, bytes([90]))
        parser = proto.Parser()
        frames = parser.feed(frame)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]["payload"], bytes([90]))
        pulse = proto.encode_request(
            proto.DEV_STEERING, proto.CMD_STEERING_SET_PULSE, 2, (1500).to_bytes(2, "big")
        )
        frames = proto.Parser().feed(pulse)
        self.assertEqual(frames[0]["payload"], b"\x05\xDC")

    def test_telemetry_layout_and_flags(self):
        payload = proto.encode_telemetry_payload(
            3,
            proto.FLAG_ARMED | proto.FLAG_LINK,
            42,
            -7,
            1234,
            3,
            0x11,
            -9000,
            12,
            -8,
        )
        t = proto.decode_telemetry(payload)
        self.assertIsNotNone(t)
        self.assertEqual(t["mode"], 3)
        self.assertTrue(t["flags"] & proto.FLAG_ARMED)
        self.assertTrue(t["flags"] & proto.FLAG_LINK)
        self.assertEqual(t["distance_mm"], 1234)
        self.assertEqual(t["yaw_cdeg"], -9000)
        self.assertEqual(t["speed_l"], 12)
        self.assertEqual(t["speed_r"], -8)

    def test_telemetry_extended_24b_and_v1_compat(self):
        p24 = proto.encode_telemetry_payload(
            3, proto.FLAG_ARMED | proto.FLAG_LINK, 25, -10, 650, 1, 0x04, 1500, 120, 115,
            failsafe_reason=2, level=60,
            flags2=proto.FLAG2_CLOSED_LOOP | proto.FLAG2_HAS_GIMBAL_YAW | proto.FLAG2_STEER_ACKERMANN,
            pwm_l=32, pwm_r=-28, pitch_deg=85, yaw_deg=105, sonar_deg=90,
        )
        self.assertEqual(len(p24), 24)
        t = proto.decode_telemetry(p24)
        self.assertIsNotNone(t)
        self.assertTrue(t["has_ext"])
        self.assertEqual(t["failsafe_reason"], 2)
        self.assertEqual(t["level"], 60)
        self.assertEqual(
            t["flags2"],
            proto.FLAG2_CLOSED_LOOP | proto.FLAG2_HAS_GIMBAL_YAW | proto.FLAG2_STEER_ACKERMANN,
        )
        self.assertEqual(t["pwm_l"], 32)
        self.assertEqual(t["pwm_r"], -28)
        self.assertEqual(t["pitch_deg"], 85)
        self.assertEqual(t["gimbal_yaw_deg"], 105)
        self.assertNotIn("yaw_deg", t)
        self.assertEqual(t["yaw_cdeg"], 1500)
        self.assertEqual(t["sonar_deg"], 90)

        p16 = proto.encode_telemetry_payload(3, 1, 10, 0, 500, 0, 0, 0, 0, 0, v1_only=True)
        self.assertEqual(len(p16), 16)
        t16 = proto.decode_telemetry(p16)
        self.assertIsNotNone(t16)
        self.assertFalse(t16["has_ext"])
        self.assertEqual(t16["pitch_deg"], proto.ANGLE_INVALID)
        self.assertEqual(t16["gimbal_yaw_deg"], proto.ANGLE_INVALID)
        self.assertNotIn("yaw_deg", t16)
        self.assertEqual(t16["sonar_deg"], proto.ANGLE_INVALID)

    def test_parser_resync_after_bad_crc(self):
        good = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 7)
        bad = bytearray(good)
        bad[-2] ^= 0xFF
        parser = proto.Parser()
        self.assertEqual(parser.feed(bytes(bad)), [])
        frames = parser.feed(good)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]["seq"], 7)

    def test_feed_ex_returns_noise_before_sync(self):
        # 固件启动打印等非协议字节应作为 noise 返回，协议帧仍正常解析。
        log = b"[STM32] TT firmware booting\r\n"
        frame = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 1)
        packets, noise = proto.Parser().feed_ex(log + frame)
        self.assertEqual(noise, log)
        self.assertEqual(len(packets), 1)
        self.assertEqual(packets[0]["seq"], 1)


if __name__ == "__main__":
    unittest.main()
