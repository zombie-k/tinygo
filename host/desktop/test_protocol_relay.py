"""host/desktop/test_protocol_relay.py — Protocol v2 & Relay v2 编解码、重组与紧凑媒体帧单测。"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import protocol as proto
import relay


class ProtocolV2Test(unittest.TestCase):
    def test_crc8_and_frame_resync(self):
        self.assertEqual(proto.crc8(b"123456789"), 0xF4)
        ping = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A)
        self.assertEqual(ping[2], proto.VERSION)
        self.assertEqual(proto.VERSION, 2)

        bad = bytearray(ping)
        bad[-2] ^= 0xFF
        p = proto.Parser()
        pkts, noise = p.feed_ex(b"boot log\n" + bytes(bad) + ping)
        self.assertEqual(len(pkts), 1)
        self.assertEqual(pkts[0]["cmd"], proto.CMD_SYSTEM_PING)
        self.assertEqual(pkts[0]["seq"], 0x2A)
        self.assertIn(b"boot log\n", noise)

    def test_telemetry_24b_roundtrip(self):
        f2 = proto.pack_flags2(ackermann=True, mailbox_ovf=True, maneuver_state=proto.MANEUVER_DONE)
        sb = proto.pack_sensor_bits(ir_mask=0x03, line_mask=0x1A)
        raw = proto.encode_telemetry_payload(
            mode=proto.MODE_OFFBOARD,
            flags=proto.FLAG_ARMED | proto.FLAG_IMU_OK | proto.FLAG_CLOSED_LOOP,
            flags2=f2,
            failsafe_reason=proto.FAILSAFE_STALL,
            throttle=42,
            turn=-15,
            distance_mm=650,
            sensor_bits=sb,
            level=55,
            yaw_cdeg=12345,
            speed_l=-320,
            speed_r=410,
            steer_deg=110,
            sonar_deg=45,
            gimbal_yaw_deg=85,
            gimbal_pitch_deg=75,
            uptime_ms16=65530,
            odom_delta=-24,
        )
        self.assertEqual(len(raw), 24)
        dec = proto.decode_telemetry(raw)
        self.assertIsNotNone(dec)
        assert dec is not None
        self.assertEqual(dec["mode"], proto.MODE_OFFBOARD)
        self.assertEqual(dec["throttle"], 42)
        self.assertEqual(dec["turn"], -15)
        self.assertEqual(dec["distance_mm"], 650)
        self.assertEqual(dec["ir_mask"], 0x03)
        self.assertEqual(dec["line_mask"], 0x1A)
        self.assertEqual(dec["yaw_cdeg"], 12345)
        self.assertAlmostEqual(dec["yaw_deg"], 123.45)
        self.assertEqual(dec["steer_deg"], 110)
        self.assertEqual(dec["sonar_deg"], 45)
        self.assertEqual(dec["gimbal_yaw_deg"], 85)
        self.assertEqual(dec["gimbal_pitch_deg"], 75)
        self.assertEqual(dec["uptime_ms16"], 65530)
        self.assertEqual(dec["odom_delta"], -24)
        self.assertTrue(dec["steer_ackermann"])
        self.assertTrue(dec["mailbox_ovf"])
        self.assertEqual(dec["maneuver_state"], proto.MANEUVER_DONE)
        self.assertIsNone(proto.decode_telemetry(raw[:16]))

    def test_status_7b_and_maneuver_builders(self):
        st = proto.decode_status(bytes([proto.RESULT_OK, proto.MODE_OFFBOARD, 1, 50, proto.FLAG_ARMED, 0x01, 0xFF]))
        self.assertIsNotNone(st)
        assert st is not None
        self.assertEqual(st["caps"], 0x01FF)
        self.assertTrue(st["armed"])
        self.assertIsNone(proto.decode_status(bytes([proto.RESULT_OK, 0, 0, 0, 0])))

        ta = proto.pack_turn_angle(-9000, 45, 3500)
        self.assertEqual(len(ta), 5)
        with self.assertRaises(ValueError):
            proto.pack_turn_angle(36000, 45, 3500)
        dd = proto.pack_drive_dist(-800, 35, hold_heading=True, timeout_ms=5000)
        self.assertEqual(len(dd), 8)


class RelayV2Test(unittest.TestCase):
    def test_split_reassemble_and_monotonic_media_drop(self):
        r = relay.Reassembler(max_slots=4, timeout_s=0.25)
        payload10 = b"A" * 2500
        chunks10 = relay.split_chunks(relay.RELAY_CHAN_MEDIA_FRAME, 10, payload10, mtu=1000)
        self.assertEqual(len(chunks10), 3)

        # 乱序到达
        out = None
        for idx in (2, 0, 1):
            pkt = relay.decode_chunk(chunks10[idx])
            self.assertIsNotNone(pkt)
            assert pkt is not None
            out = r.feed(pkt, now=1.0)
        self.assertEqual(out, payload10)

        # 更旧的 FrameID=9 必须被单调门控丢弃
        old_chunk = relay.encode_chunk(relay.RELAY_CHAN_MEDIA_FRAME, 9, 0, 1, b"stale")
        old_pkt = relay.decode_chunk(old_chunk)
        assert old_pkt is not None
        self.assertIsNone(r.feed(old_pkt, now=1.01))
        self.assertGreaterEqual(r.stats.dropped_stale_media, 1)

    def test_media_frame_binary_telemetry_roundtrip(self):
        tel_raw = proto.encode_telemetry_payload(
            mode=proto.MODE_OFFBOARD,
            flags=proto.FLAG_ARMED | proto.FLAG_IMU_OK,
            yaw_cdeg=4500,
            steer_deg=92,
            gimbal_pitch_deg=75,
            gimbal_yaw_deg=90,
            uptime_ms16=1234,
            odom_delta=12,
        )
        meta = {
            "ts_ms": 999,
            "owner": relay.OWNER_VISION,
            "vision": {
                "vision_mode": relay.VISION_TRACK,
                "detector": "yolo26pose",
                "frame_w": 640,
                "frame_h": 480,
                "fps": 18.5,
                "boxes": [{"x": 100, "y": 50, "w": 80, "h": 160, "score": 0.92, "keypoints": [{"x": 140, "y": 70, "conf": 0.95}]}],
                "decision": {"state": "BLOCKED", "mode": "cascade", "has_selected": True, "selected_index": 0, "block_reason": "sonar_350mm"},
                "cmd": {"throttle": 0, "turn": 0, "pitch": 75, "yaw": 90},
            },
        }
        wire = relay.encode_media_frame(meta, telemetry_bytes=tel_raw, jpeg=b"\xff\xd8FAKEJPG\xff\xd9")
        mf = relay.decode_media_frame(wire)
        self.assertIsNotNone(mf)
        assert mf is not None
        self.assertEqual(mf.meta["owner"], relay.OWNER_VISION)
        self.assertEqual(mf.meta["vision"]["decision"]["block_reason"], "sonar_350mm")
        self.assertIsNotNone(mf.telemetry)
        assert mf.telemetry is not None
        self.assertEqual(mf.telemetry["gimbal_pitch_deg"], 75)
        self.assertEqual(mf.telemetry["steer_deg"], 92)
        self.assertEqual(mf.telemetry["uptime_ms16"], 1234)
        self.assertEqual(mf.jpeg, b"\xff\xd8FAKEJPG\xff\xd9")

        # tel_len=0 也必须合法解码
        wire0 = relay.encode_media_frame({"ts_ms": 1, "owner": relay.OWNER_PC}, telemetry_bytes=b"", jpeg=b"JPG")
        mf0 = relay.decode_media_frame(wire0)
        self.assertIsNotNone(mf0)
        assert mf0 is not None
        self.assertIsNone(mf0.telemetry)
        self.assertEqual(mf0.jpeg, b"JPG")


if __name__ == "__main__":
    unittest.main()
