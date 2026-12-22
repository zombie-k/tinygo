"""host/desktop/relay.py 与 CarClient UDP 中继通道单元测试。"""
from __future__ import annotations

import json
import re
import socket
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import protocol as proto  # noqa: E402
import relay  # noqa: E402
from client import CarClient, parse_endpoint  # noqa: E402
from ui.styles import (  # noqa: E402
    DEFAULT_UDP_PRESETS,
    build_port_options,
    filter_keypoints,
    permission_state,
    ui_control_matrix,
    vision_ui_state,
)


class TestRelayCodec(unittest.TestCase):
    def test_split_reassemble_out_of_order_and_drop(self) -> None:
        payload = bytes((i * 17 + 3) & 0xFF for i in range(15000))
        chunks = relay.split_chunks(relay.CHAN_MEDIA_FRAME, 7, payload, mtu=1200)
        self.assertEqual(len(chunks), 13)

        r = relay.Reassembler(max_slots=4, timeout_s=0.25)
        now = 100.0
        # 丢一片的帧 6 不得污染帧 7
        bad = relay.split_chunks(relay.CHAN_MEDIA_FRAME, 6, b"X" * 3000, mtu=1200)
        self.assertIsNone(r.feed(relay.decode_chunk(bad[0]), now))

        got = None
        for raw in reversed(chunks):
            pkt = relay.decode_chunk(raw)
            self.assertIsNotNone(pkt)
            got = r.feed(pkt, now)
        self.assertEqual(got, payload)

    def test_media_frame_roundtrip(self) -> None:
        meta = {"ts_ms": 12345, "owner": relay.OWNER_VISION, "vision": {"detector": "yolo", "state": "TRACK"}}
        jpeg = b"\xff\xd8\xff\xe0TEST\xff\xd9"
        raw = relay.encode_media_frame(meta, jpeg)
        dec = relay.decode_media_frame(raw)
        self.assertIsNotNone(dec)
        got_meta, got_jpeg = dec
        self.assertEqual(got_meta, meta)
        self.assertEqual(got_jpeg, jpeg)

    def test_media_frame_keypoints_roundtrip(self) -> None:
        face5 = [[100.5, 80.2, 0.951], [140.5, 80.4, 0.951], [120.1, 102.3, 0.951], [105.0, 125.6, 0.951], [136.2, 125.8, 0.951]]
        pose17 = [[200.0 + i * 4.0, 100.0 + i * 6.0, 0.85] for i in range(17)]
        meta = {
            "ts_ms": 23456,
            "owner": relay.OWNER_PC,
            "vision": {
                "vision_mode": relay.VISION_DETECT,
                "detector": "yolo26pose",
                "state": "DETECT",
                "frame_w": 640,
                "frame_h": 480,
                "boxes": [
                    {"x": 80, "y": 60, "w": 80, "h": 90, "score": 0.95, "keypoints": face5},
                    {"x": 190, "y": 90, "w": 120, "h": 260, "score": 0.88, "keypoints": pose17},
                    {"x": 10, "y": 10, "w": 40, "h": 40, "score": 0.72},
                ],
            },
        }
        raw = relay.encode_media_frame(meta, b"\xff\xd8\xff\xd9")
        dec = relay.decode_media_frame(raw)
        self.assertIsNotNone(dec)
        got_meta, _ = dec
        boxes = got_meta["vision"]["boxes"]
        self.assertEqual(boxes[0]["keypoints"], face5)
        self.assertEqual(boxes[1]["keypoints"], pose17)
        self.assertNotIn("keypoints", boxes[2])

    def test_go_relay_contract_sync(self) -> None:
        """校验 host/desktop/relay.py 与 Go pkg/relay 源码中的线缆常量及 JSON 字段保持一致。"""
        repo_root = Path(__file__).resolve().parents[2]
        pkt_go = (repo_root / "pkg/relay/packet.go").read_text(encoding="utf-8")
        ctl_go = (repo_root / "pkg/relay/control.go").read_text(encoding="utf-8")
        med_go = (repo_root / "pkg/relay/media.go").read_text(encoding="utf-8")

        def go_int(src: str, name: str) -> int:
            m = re.search(rf"^\s*{name}\b[^=\n]*=\s*(0x[0-9A-Fa-f]+|\d+)", src, re.M)
            self.assertIsNotNone(m, f"missing Go const {name}")
            return int(m.group(1), 0)

        def go_str(src: str, name: str) -> str:
            m = re.search(rf'^\s*{name}\b[^=\n]*=\s*"([^"]+)"', src, re.M)
            self.assertIsNotNone(m, f"missing Go const {name}")
            return m.group(1)

        def go_struct_json_keys(src: str, struct_name: str) -> set[str]:
            m = re.search(rf"type\s+{struct_name}\s+struct\s*\{{(.*?)\n\}}", src, re.S)
            self.assertIsNotNone(m, f"missing Go struct {struct_name}")
            return set(re.findall(r'`json:"([^",]+)', m.group(1)))

        self.assertEqual(relay.MAGIC0, go_int(pkt_go, "Magic0"))
        self.assertEqual(relay.MAGIC1, go_int(pkt_go, "Magic1"))
        self.assertEqual(relay.VERSION, go_int(pkt_go, "Version"))
        self.assertEqual(relay.HEADER_LEN, go_int(pkt_go, "HeaderLen"))
        self.assertEqual(relay.DEFAULT_MTU, go_int(pkt_go, "DefaultMTU"))
        self.assertEqual(relay.CHAN_PROTO_TX, go_int(pkt_go, "ChanProtoTx"))
        self.assertEqual(relay.CHAN_PROTO_RX, go_int(pkt_go, "ChanProtoRx"))
        self.assertEqual(relay.CHAN_AGENT_CMD, go_int(pkt_go, "ChanAgentCmd"))
        self.assertEqual(relay.CHAN_AGENT_RSP, go_int(pkt_go, "ChanAgentRsp"))
        self.assertEqual(relay.CHAN_MEDIA_FRAME, go_int(pkt_go, "ChanMediaFrame"))

        self.assertEqual(relay.OWNER_PC, go_str(ctl_go, "OwnerPC"))
        self.assertEqual(relay.OWNER_VISION, go_str(ctl_go, "OwnerVision"))
        self.assertEqual(relay.VISION_OFF, go_str(ctl_go, "VisionOff"))
        self.assertEqual(relay.VISION_STREAM, go_str(ctl_go, "VisionStream"))
        self.assertEqual(relay.VISION_DETECT, go_str(ctl_go, "VisionDetect"))
        self.assertEqual(relay.VISION_TRACK, go_str(ctl_go, "VisionTrack"))
        self.assertEqual(relay.OP_SUBSCRIBE, go_str(ctl_go, "OpSubscribe"))
        self.assertEqual(relay.OP_UNSUBSCRIBE, go_str(ctl_go, "OpUnsubscribe"))
        self.assertEqual(relay.OP_SET_OWNER, go_str(ctl_go, "OpSetOwner"))
        self.assertEqual(relay.OP_SET_VISION, go_str(ctl_go, "OpSetVision"))
        self.assertEqual(relay.OP_RESET_TRACKER, go_str(ctl_go, "OpResetTracker"))
        self.assertEqual(relay.OP_GET_STATE, go_str(ctl_go, "OpGetState"))

        cmd_keys = go_struct_json_keys(ctl_go, "AgentCmd")
        rsp_keys = go_struct_json_keys(ctl_go, "AgentRsp")
        meta_keys = go_struct_json_keys(med_go, "FrameMeta")
        vis_keys = go_struct_json_keys(med_go, "VisionMeta")
        box_keys = go_struct_json_keys(med_go, "VisionBox")

        self.assertTrue({"op", "want_video", "jpeg_quality", "owner", "vision_mode", "track_mode", "yaw_kp", "yaw_kd", "pitch_kp", "pitch_kd"} <= cmd_keys)
        self.assertTrue({"ok", "error", "owner", "has_vision", "has_detector", "vision_mode", "track_mode", "yaw_kp", "yaw_kd", "pitch_kp", "pitch_kd"} <= rsp_keys)
        self.assertEqual(meta_keys, {"ts_ms", "owner", "telemetry", "vision"})
        self.assertTrue({"vision_mode", "detector", "track_mode", "state", "frame_w", "frame_h", "fps", "infer_ms", "boxes", "target_throttle", "target_turn", "target_pitch", "target_yaw"} <= vis_keys)
        self.assertEqual(box_keys, {"x", "y", "w", "h", "score", "keypoints"})

    def test_parse_endpoint(self) -> None:
        self.assertEqual(parse_endpoint("/dev/ttyUSB0"), ("serial", "/dev/ttyUSB0"))
        self.assertEqual(parse_endpoint("serial:///dev/rfcomm0"), ("serial", "/dev/rfcomm0"))
        self.assertEqual(parse_endpoint("udp://192.168.1.50:9000"), ("udp", "192.168.1.50:9000"))
        with self.assertRaises(ValueError):
            parse_endpoint("udp://missing-port")

    def test_encode_chunk_rejects_oversized_and_decode_media_rejects_non_dict(self) -> None:
        with self.assertRaises(ValueError):
            relay.encode_chunk(relay.CHAN_PROTO_TX, 1, 0, 1, b"x" * 0x10000)

        for bad_json in (b"null", b"[]", b"123", b'"str"'):
            raw = len(bad_json).to_bytes(4, "big") + bad_json
            self.assertIsNone(relay.decode_media_frame(raw))


class TestUDPClientLoopback(unittest.TestCase):
    def test_udp_request_and_media_receive(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        srv.bind(("127.0.0.1", 0))
        srv.settimeout(0.1)
        port = srv.getsockname()[1]
        stop = threading.Event()
        want_jpeg = b"\xff\xd8\x01\x02\x03\xff\xd9"

        def echo_server() -> None:
            parser = proto.Parser()
            fid = 1
            while not stop.is_set():
                try:
                    data, raddr = srv.recvfrom(2048)
                except socket.timeout:
                    continue
                pkt = relay.decode_chunk(data)
                if pkt is None:
                    continue
                if pkt.channel == relay.CHAN_AGENT_CMD:
                    rsp = json.dumps({"ok": True, "owner": "vision", "has_vision": True}).encode("utf-8")
                    fid += 1
                    for c in relay.split_chunks(relay.CHAN_AGENT_RSP, fid, rsp):
                        srv.sendto(c, raddr)
                elif pkt.channel == relay.CHAN_PROTO_TX:
                    pkts, _ = parser.feed_ex(pkt.payload)
                    for p in pkts:
                        # 推送一帧多片 MEDIA_FRAME + 一帧标准 RSP
                        mf = relay.encode_media_frame({"ts_ms": 1, "owner": relay.OWNER_VISION, "vision": {"state": "TRACK"}}, want_jpeg)
                        fid += 1
                        for c in relay.split_chunks(relay.CHAN_MEDIA_FRAME, fid, mf, mtu=16):
                            srv.sendto(c, raddr)
                        body = bytes([proto.VER, proto.TYPE_RSP, p["dev"], p["cmd"], p["seq"], 1, proto.RESULT_OK])
                        rsp_bytes = bytes([0xAA, 0x55]) + body + bytes([proto.crc8(body), proto.TAIL])
                        fid += 1
                        for c in relay.split_chunks(relay.CHAN_PROTO_RX, fid, rsp_bytes):
                            srv.sendto(c, raddr)

        th = threading.Thread(target=echo_server, daemon=True)
        th.start()
        cli = CarClient()
        try:
            cli.connect(f"udp://127.0.0.1:{port}")
            self.assertTrue(cli.connected)
            self.assertTrue(cli.is_udp)
            cli.send(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING)

            got_rx = False
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                for ev in cli.drain():
                    if ev.direction == "rx" and ev.packet["cmd"] == proto.CMD_SYSTEM_PING:
                        got_rx = True
                seq, meta, jpeg = cli.latest_media()
                st = cli.latest_agent_state()
                if got_rx and seq > 0 and st is not None:
                    break
                time.sleep(0.02)

            self.assertTrue(got_rx)
            seq, meta, jpeg = cli.latest_media()
            self.assertGreater(seq, 0)
            self.assertEqual(meta["owner"], "vision")
            self.assertEqual(jpeg, want_jpeg)
            st = cli.latest_agent_state()
            self.assertIsNotNone(st)
            self.assertTrue(st["ok"])
        finally:
            cli.disconnect()
            stop.set()
            th.join(timeout=1.0)
            srv.close()

    def test_udp_agent_rsp_error_reported_as_event(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        srv.bind(("127.0.0.1", 0))
        srv.settimeout(0.1)
        port = srv.getsockname()[1]
        stop = threading.Event()

        def err_server() -> None:
            fid = 1
            while not stop.is_set():
                try:
                    data, raddr = srv.recvfrom(2048)
                except socket.timeout:
                    continue
                pkt = relay.decode_chunk(data)
                if pkt is None or pkt.channel != relay.CHAN_AGENT_CMD:
                    continue
                cmd = json.loads(pkt.payload.decode("utf-8"))
                if cmd.get("op") == relay.OP_SET_VISION:
                    rsp = {
                        "ok": False,
                        "error": "detector not loaded (start agent with -model)",
                        "owner": relay.OWNER_PC,
                        "has_vision": True,
                        "has_detector": False,
                        "vision_mode": relay.VISION_STREAM,
                    }
                else:
                    rsp = {
                        "ok": True,
                        "owner": relay.OWNER_PC,
                        "has_vision": True,
                        "has_detector": False,
                        "vision_mode": relay.VISION_STREAM,
                    }
                fid += 1
                raw = json.dumps(rsp).encode("utf-8")
                for c in relay.split_chunks(relay.CHAN_AGENT_RSP, fid, raw):
                    srv.sendto(c, raddr)

        th = threading.Thread(target=err_server, daemon=True)
        th.start()
        cli = CarClient()
        try:
            cli.connect(f"udp://127.0.0.1:{port}")
            cli.send_agent_cmd({"op": relay.OP_SET_VISION, "vision_mode": relay.VISION_DETECT})
            got_err = ""
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline and not got_err:
                for ev in cli.drain():
                    if ev.direction == "err":
                        got_err = str(ev.packet.get("error", ""))
                time.sleep(0.02)
            self.assertIn("detector not loaded", got_err)
        finally:
            cli.disconnect()
            stop.set()
            th.join(timeout=1.0)
            srv.close()


class TestDesktopUIHelpers(unittest.TestCase):
    def test_filter_keypoints_face5_and_anomalies(self) -> None:
        raw = [
            [10.0, 20.0, 0.9],               # valid
            [float("nan"), 20.0, 0.9],       # NaN -> None
            [641.0, 20.0, 0.9],              # out of bounds -> None
            [10.0, 20.0, 0.0],               # below 1e-6 -> None
            [True, 20.0, 0.9],               # bool -> None
        ]
        kind, pts = filter_keypoints(raw, 640, 480)
        self.assertEqual(kind, "face5")
        self.assertEqual(len(pts), 5)
        self.assertEqual(pts[0], (10.0, 20.0, 0.9))
        self.assertEqual(pts[1:], [None, None, None, None])

    def test_filter_keypoints_coco17_and_invalid_lengths(self) -> None:
        raw = [[100.0 + i, 50.0 + i, 0.8] for i in range(17)]
        raw[1] = [101.0, 51.0, 0.29]            # below 0.30 -> None
        raw[2] = [float("inf"), 52.0, 0.9]      # Inf -> None
        raw[3] = [-0.1, 53.0, 0.9]              # negative coord -> None
        raw[4] = [104.0, 480.5, 0.9]            # > frame_h -> None
        raw[5] = [105.0, 55.0]                  # short tuple -> None
        kind, pts = filter_keypoints(raw, 640, 480)
        self.assertEqual(kind, "coco17")
        self.assertEqual(len(pts), 17)
        self.assertIsNotNone(pts[0])
        for idx in (1, 2, 3, 4, 5):
            self.assertIsNone(pts[idx])
        self.assertIsNotNone(pts[16])

        for bad in (None, [], [[1, 2, 0.9]] * 3, [[1, 2, 0.9]] * 16, [[1, 2, 0.9]] * 18):
            self.assertEqual(filter_keypoints(bad, 640, 480), ("", []))
        self.assertEqual(filter_keypoints(raw, 0, 480), ("", []))

    def test_build_port_options_presets_dedup_and_priority(self) -> None:
        # 无物理串口时保留默认 UDP 预置并默认选中
        opts, sel = build_port_options([])
        self.assertEqual(opts, list(DEFAULT_UDP_PRESETS))
        self.assertEqual(sel, DEFAULT_UDP_PRESETS[0])

        # 物理串口 + 记忆地址 + 默认预置去重保序，记忆地址优先于首个串口
        opts, sel = build_port_options(
            ["/dev/ttyUSB0", "/dev/ttyUSB0"],
            last_port="udp://192.168.1.50:9000",
        )
        self.assertEqual(opts, ["/dev/ttyUSB0", "udp://192.168.1.50:9000", "udp://127.0.0.1:9000"])
        self.assertEqual(sel, "udp://192.168.1.50:9000")

        # CLI/当前输入 prefer 优先于记忆地址，且重复项不重复加入
        opts, sel = build_port_options(
            ["/dev/ttyUSB0"],
            prefer="udp://10.0.0.8:9000",
            last_port="udp://127.0.0.1:9000",
        )
        self.assertEqual(opts, ["/dev/ttyUSB0", "udp://127.0.0.1:9000", "udp://10.0.0.8:9000"])
        self.assertEqual(sel, "udp://10.0.0.8:9000")

    def test_vision_ui_state_matrix(self) -> None:
        # 串口 / Demo / 未连接：无视觉流，不锁定
        s_serial = vision_ui_state({"connected": True, "is_udp": False, "agent": {"owner": "vision", "has_vision": True}})
        self.assertFalse(s_serial["is_udp"])
        self.assertFalse(s_serial["can_stream"])
        self.assertFalse(s_serial["vision_owned"])

        s_disc = vision_ui_state({"connected": False, "is_udp": True, "agent": {"owner": "vision", "has_vision": True}})
        self.assertFalse(s_disc["is_udp"])
        self.assertFalse(s_disc["vision_owned"])

        # UDP 纯中继（无摄像头插件）
        s_relay = vision_ui_state({"connected": True, "is_udp": True, "agent": {"owner": "pc", "has_vision": False}})
        self.assertTrue(s_relay["is_udp"])
        self.assertFalse(s_relay["can_stream"])
        self.assertFalse(s_relay["can_detect"])
        self.assertFalse(s_relay["vision_owned"])

        # UDP 有视觉但无模型（has_detector=False）：仅 STREAM 可用
        s_nodet = vision_ui_state({
            "connected": True,
            "is_udp": True,
            "agent": {"owner": "pc", "has_vision": True, "has_detector": False},
        })
        self.assertTrue(s_nodet["can_stream"])
        self.assertFalse(s_nodet["can_detect"])
        self.assertEqual(s_nodet["vision_mode"], "stream")
        self.assertFalse(s_nodet["vision_owned"])

        # UDP 完整模型 + TRACK / OwnerVision：触发视觉接管锁定
        s_track = vision_ui_state({
            "connected": True,
            "is_udp": True,
            "agent": {"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track", "track_mode": "cascade"},
        })
        self.assertTrue(s_track["can_stream"])
        self.assertTrue(s_track["can_detect"])
        self.assertEqual(s_track["vision_mode"], "track")
        self.assertEqual(s_track["track_mode"], "cascade")
        self.assertTrue(s_track["vision_owned"])

        # 仅 vision_mode == "track" 也视为 vision_owned
        s_track_only = vision_ui_state({
            "connected": True,
            "is_udp": True,
            "agent": {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "track"},
        })
        self.assertTrue(s_track_only["vision_owned"])

    def test_permission_state_with_owner_vision_and_failsafe(self) -> None:
        def make_snap(**overrides):
            tel = {
                "mode": 3,
                "mode_name": "Offboard",
                "armed": True,
                "failsafe": False,
            }
            tel.update(overrides.pop("telemetry", {}))
            base = {
                "connected": True,
                "is_udp": False,
                "uart_drive": True,
                "agent": None,
                "telemetry": tel,
            }
            base.update(overrides)
            return base

        # 1. 未连接
        lvl, _, drive_ok, tune_ok = permission_state(make_snap(connected=False))
        self.assertEqual((lvl, drive_ok, tune_ok), ("off", False, False))

        # 2. 串口 Offboard + Armed + uart_drive -> PERM_DRIVE
        lvl, _, drive_ok, tune_ok = permission_state(make_snap())
        self.assertEqual((lvl, drive_ok, tune_ok), ("ok", True, True))

        # 3. UDP OwnerVision / TRACK -> 锁定 PC 驾驶与调参写命令，与 Hub isReadOnlyFrame 白名单一致
        lvl, txt, drive_ok, tune_ok = permission_state(make_snap(
            is_udp=True,
            agent={"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
        ))
        self.assertEqual((lvl, drive_ok, tune_ok), ("info", False, False))
        self.assertIn("VISION", txt)

        # 4. Failsafe 优先级高于 OwnerVision；视觉接管期间调参写命令仍拒绝
        lvl, txt, drive_ok, tune_ok = permission_state(make_snap(
            is_udp=True,
            agent={"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
            telemetry={"armed": False, "failsafe": True},
        ))
        self.assertEqual((lvl, drive_ok, tune_ok), ("bad", False, False))
        self.assertIn("FAILSAFE", txt)

        # 5. UDP PC 接管（DETECT）恢复正常 PERM_DRIVE
        lvl, _, drive_ok, tune_ok = permission_state(make_snap(
            is_udp=True,
            agent={"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"},
        ))
        self.assertEqual((lvl, drive_ok, tune_ok), ("ok", True, True))

    def test_ui_control_matrix_udp_vision_states(self) -> None:
        base = {
            "connected": True,
            "is_udp": True,
            "uart_drive": False,
            "fw_caps": 0x01FF,
            "telemetry": {"mode": 0, "mode_name": "RC", "armed": False, "failsafe": False, "pwm_l": 0, "pwm_r": 0},
        }
        # 纯中继：三态按钮全禁用
        m_relay = ui_control_matrix({**base, "agent": {"owner": "pc", "has_vision": False, "has_detector": False}})
        self.assertFalse(m_relay["vision_stream"][0])
        self.assertFalse(m_relay["vision_detect"][0])
        self.assertFalse(m_relay["vision_track"][0])

        # 无模型：仅 STREAM 可用
        m_nodet = ui_control_matrix({**base, "agent": {"owner": "pc", "has_vision": True, "has_detector": False}})
        self.assertTrue(m_nodet["vision_stream"][0])
        self.assertFalse(m_nodet["vision_detect"][0])
        self.assertFalse(m_nodet["vision_track"][0])

        # 有模型 + RC 未武装：三态全可用
        m_ok = ui_control_matrix({**base, "agent": {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"}})
        self.assertTrue(m_ok["vision_stream"][0])
        self.assertTrue(m_ok["vision_detect"][0])
        self.assertTrue(m_ok["vision_track"][0])

        # 有模型 + RC 已武装：STREAM/DETECT 可用，TRACK 禁用（需先 DISARM）
        m_rc_arm = ui_control_matrix({
            **base,
            "telemetry": {**base["telemetry"], "armed": True},
            "agent": {"owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect"},
        })
        self.assertTrue(m_rc_arm["vision_stream"][0])
        self.assertTrue(m_rc_arm["vision_detect"][0])
        self.assertFalse(m_rc_arm["vision_track"][0])
        self.assertIn("DISARM", m_rc_arm["vision_track"][1])

        # OwnerVision / TRACK：DISARM 必须保持可用（BUG-01）
        m_track = ui_control_matrix({
            **base,
            "telemetry": {**base["telemetry"], "mode": 3, "mode_name": "Offboard", "armed": True},
            "agent": {"owner": "vision", "has_vision": True, "has_detector": True, "vision_mode": "track"},
        })
        self.assertTrue(m_track["disarm"][0])
        self.assertTrue(m_track["stop"][0])
        self.assertTrue(m_track["read"][0])
        self.assertFalse(m_track["offboard_arm"][0])


if __name__ == "__main__":
    unittest.main()
