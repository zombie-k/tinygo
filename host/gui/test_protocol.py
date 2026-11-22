"""Tests for host/gui/protocol.py (run from the repo root):

    python3 -m unittest discover -s host/gui -p 'test_*.py'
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
    def test_golden_vector(self):
        # Standard CRC-8/ATM vector: "123456789" -> 0xF4.
        self.assertEqual(crc8(b"123456789"), 0xF4)

    def test_empty(self):
        self.assertEqual(crc8(b""), 0x00)


class EncodeDecodeTest(unittest.TestCase):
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
        for length in range(protocol.MAX_PAYLOAD + 1):
            payload = bytes((i * 7 + 3) & 0xFF for i in range(length))
            frame = Frame(TYPE_REQ, protocol.DEV_CHASSIS, 0x01, length, payload)
            encoded = frame.to_bytes()
            self.assertEqual(len(encoded), 8 + length + 2)
            decoded, consumed = decode_frame(encoded)
            self.assertEqual(consumed, len(encoded))
            self.assertEqual(decoded, frame)

    def test_rejects_oversized_payload(self):
        with self.assertRaises(ValueError):
            encode_frame(TYPE_REQ, DEV_SYSTEM, 0x01, 1, bytes(protocol.MAX_PAYLOAD + 1))

    def test_decoder_resyncs_after_bad_crc(self):
        bad = bytearray(GOLDEN_PING)
        bad[-2] ^= 0xFF
        decoder = Decoder()
        frames = decoder.feed(bytes(bad) + GOLDEN_PING)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].cmd, CMD_SYSTEM_PING)
        self.assertEqual(frames[0].seq, 0x2A)

    def test_decoder_keeps_partial_frame(self):
        decoder = Decoder()
        self.assertEqual(decoder.feed(GOLDEN_PING[:5]), [])
        frames = decoder.feed(GOLDEN_PING[5:])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0], Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A))

    def test_decoder_keeps_split_sync_byte(self):
        # A serial read may split the AA 55 sync pair across two chunks.
        decoder = Decoder()
        self.assertEqual(decoder.feed(GOLDEN_PING[:1]), [])
        frames = decoder.feed(GOLDEN_PING[1:])
        self.assertEqual(frames, [Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A)])

    def test_decoder_handles_doubled_sync0(self):
        # AA AA 55 is still a valid start; the lone AA must not be dropped.
        doubled = b"\xAA" + GOLDEN_PING
        decoder = Decoder()
        self.assertEqual(decoder.feed(doubled[:2]), [])
        frames = decoder.feed(doubled[2:])
        self.assertEqual(frames, [Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A)])

    def test_decode_frame_keeps_trailing_sync0(self):
        # keep_from points at a trailing SYNC0, but only at a real lone sync.
        self.assertEqual(decode_frame(b"\x00\xAA"), (None, 1))
        self.assertEqual(decode_frame(b"\x00\xAA\xAA"), (None, 2))
        self.assertEqual(decode_frame(b"\x00\x55"), (None, 2))
        self.assertEqual(decode_frame(b""), (None, 0))

    def test_decoder_skips_noise(self):
        decoder = Decoder()
        noise = bytes.fromhex("00 FF AA 13 55 AA AA 55 02 99 AA")
        frames = decoder.feed(noise + GOLDEN_PING)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].cmd, CMD_SYSTEM_PING)


class TelemetryTest(unittest.TestCase):
    # Same values as pkg/protocol TestTelemetryGoldenLayout.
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
        self.assertEqual(self.telemetry().to_payload(), self.GOLDEN_PAYLOAD)

    def test_round_trip(self):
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
        tel = self.telemetry()
        self.assertEqual(decode_telemetry(tel.to_bytes()), tel)

    def test_rejects_wrong_length_or_kind(self):
        wrong = Frame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, 1, b"\x00" * 15)
        self.assertIsNone(decode_telemetry(wrong))
        other = Frame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 1, b"")
        self.assertIsNone(decode_telemetry(other))

    def test_flag_helpers(self):
        tel = Telemetry(flags=0b01000001, distance_mm=0xFFFF)
        self.assertTrue(tel.armed)
        self.assertTrue(tel.link)
        self.assertFalse(tel.ps2)
        self.assertFalse(tel.distance_valid)


if __name__ == "__main__":
    unittest.main()
