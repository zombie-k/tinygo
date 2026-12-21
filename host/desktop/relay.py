"""
host/desktop/relay.py — 与 Go 端 pkg/relay 完全对齐的 Python 中继 UDP 协议层（零外部依赖）。

帧格式（14 字节大端头，MTU <= 1200B）：
  [0..1]   Magic       = 0xCA 0xFE
  [2]      Version     = 0x01
  [3]      Channel     = 0x01 PROTO_TX / 0x02 PROTO_RX / 0x03 AGENT_CMD / 0x04 AGENT_RSP / 0x05 MEDIA_FRAME
  [4..7]   FrameID     = uint32 BE
  [8..9]   ChunkIdx    = uint16 BE
  [10..11] TotalChunks = uint16 BE
  [12..13] PayloadLen  = uint16 BE
  [14..]   Payload

MEDIA_FRAME 逻辑载荷：
  [0..3]         metaLen (uint32 BE)
  [4..4+metaLen] JSON Meta (UTF-8)；其中 vision.boxes[*] 可选 keypoints: [[x, y, conf], ...]
                 （原图像素坐标 1 位小数 / 置信度 3 位小数，无关键点模型省略该键）
  [4+metaLen..]  原始 JPEG 字节（无摄像头时长度为 0）
"""
from __future__ import annotations

import json
import struct
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

MAGIC0 = 0xCA
MAGIC1 = 0xFE
VERSION = 0x01
HEADER_FMT = ">BBBB I H H H"
HEADER_LEN = struct.calcsize(HEADER_FMT)  # 14
DEFAULT_MTU = 1200
MAX_PACKET_BYTES = HEADER_LEN + 1472
MAX_FRAME_BYTES = 2 << 20
MAX_CHUNKS = 2048

CHAN_PROTO_TX = 0x01
CHAN_PROTO_RX = 0x02
CHAN_AGENT_CMD = 0x03
CHAN_AGENT_RSP = 0x04
CHAN_MEDIA_FRAME = 0x05

OWNER_PC = "pc"
OWNER_VISION = "vision"

VISION_OFF = "off"
VISION_STREAM = "stream"
VISION_DETECT = "detect"
VISION_TRACK = "track"

OP_SUBSCRIBE = "subscribe"
OP_UNSUBSCRIBE = "unsubscribe"
OP_SET_OWNER = "set_owner"
OP_SET_VISION = "set_vision"
OP_RESET_TRACKER = "reset_tracker"
OP_GET_STATE = "get_state"


@dataclass
class Packet:
    channel: int
    frame_id: int
    chunk_idx: int
    total_chunks: int
    payload: bytes


def encode_chunk(channel: int, frame_id: int, chunk_idx: int, total_chunks: int, payload: bytes) -> bytes:
    if len(payload) > 0xFFFF:
        raise ValueError("chunk payload exceeds uint16")
    header = struct.pack(
        HEADER_FMT,
        MAGIC0,
        MAGIC1,
        VERSION,
        channel & 0xFF,
        frame_id & 0xFFFFFFFF,
        chunk_idx & 0xFFFF,
        total_chunks & 0xFFFF,
        len(payload) & 0xFFFF,
    )
    return header + payload


def decode_chunk(raw: bytes) -> Optional[Packet]:
    if len(raw) < HEADER_LEN:
        return None
    m0, m1, ver, ch, fid, cidx, total, plen = struct.unpack_from(HEADER_FMT, raw, 0)
    if m0 != MAGIC0 or m1 != MAGIC1 or ver != VERSION:
        return None
    if ch < CHAN_PROTO_TX or ch > CHAN_MEDIA_FRAME:
        return None
    if total == 0 or total > MAX_CHUNKS or cidx >= total or len(raw) < HEADER_LEN + plen:
        return None
    return Packet(
        channel=ch,
        frame_id=fid,
        chunk_idx=cidx,
        total_chunks=total,
        payload=raw[HEADER_LEN : HEADER_LEN + plen],
    )


def split_chunks(channel: int, frame_id: int, payload: bytes, mtu: int = DEFAULT_MTU) -> List[bytes]:
    if len(payload) > MAX_FRAME_BYTES:
        raise ValueError("frame exceeds max size")
    if mtu <= 0:
        mtu = DEFAULT_MTU
    if mtu > 0xFFFF:
        raise ValueError("mtu exceeds uint16")
    if not payload:
        return [encode_chunk(channel, frame_id, 0, 1, b"")]
    total = (len(payload) + mtu - 1) // mtu
    if total > MAX_CHUNKS or total > 0xFFFF:
        raise ValueError("frame requires too many chunks")
    out: List[bytes] = []
    for i in range(total):
        part = payload[i * mtu : (i + 1) * mtu]
        out.append(encode_chunk(channel, frame_id, i, total, part))
    return out


class Reassembler:
    """容错多槽位分片重组器（乱序/重复安全，丢包不串帧、不阻塞）。"""

    def __init__(self, max_slots: int = 4, timeout_s: float = 0.25) -> None:
        self._max_slots = max(2, max_slots)
        self._timeout_s = timeout_s if timeout_s > 0 else 0.25
        self._slots: Dict[Tuple[int, int], Dict] = {}

    def feed(self, pkt: Packet, now: Optional[float] = None) -> Optional[bytes]:
        if pkt.total_chunks <= 0 or pkt.total_chunks > MAX_CHUNKS or pkt.chunk_idx < 0 or pkt.chunk_idx >= pkt.total_chunks:
            return None
        if pkt.total_chunks == 1:
            if len(pkt.payload) > MAX_FRAME_BYTES:
                return None
            return pkt.payload
        ts = time.monotonic() if now is None else now
        expired = [k for k, s in self._slots.items() if ts - s["ts"] > self._timeout_s]
        for k in expired:
            del self._slots[k]

        key = (pkt.channel, pkt.frame_id)
        slot = self._slots.get(key)
        if slot is None:
            if len(self._slots) >= self._max_slots:
                oldest_key = min(self._slots.items(), key=lambda kv: kv[1]["ts"])[0]
                del self._slots[oldest_key]
            slot = {
                "total": pkt.total_chunks,
                "chunks": [None] * pkt.total_chunks,
                "received": 0,
                "bytes": 0,
                "ts": ts,
            }
            self._slots[key] = slot

        if slot["total"] != pkt.total_chunks:
            del self._slots[key]
            return None

        if slot["chunks"][pkt.chunk_idx] is None:
            slot["ts"] = ts
            if slot["bytes"] + len(pkt.payload) > MAX_FRAME_BYTES:
                del self._slots[key]
                return None
            slot["chunks"][pkt.chunk_idx] = pkt.payload
            slot["received"] += 1
            slot["bytes"] += len(pkt.payload)

        if slot["received"] < slot["total"]:
            return None

        data = b"".join(slot["chunks"])
        del self._slots[key]
        return data


def encode_media_frame(meta: Dict, jpeg: bytes = b"") -> bytes:
    meta_bytes = json.dumps(meta, separators=(",", ":")).encode("utf-8")
    if 4 + len(meta_bytes) + len(jpeg) > MAX_FRAME_BYTES:
        raise ValueError("media frame exceeds max size")
    return struct.pack(">I", len(meta_bytes)) + meta_bytes + jpeg


def decode_media_frame(raw: bytes) -> Optional[Tuple[Dict, bytes]]:
    if len(raw) < 4:
        return None
    (meta_len,) = struct.unpack_from(">I", raw, 0)
    if meta_len <= 0 or 4 + meta_len > len(raw):
        return None
    try:
        meta = json.loads(raw[4 : 4 + meta_len].decode("utf-8"))
    except Exception:
        return None
    if not isinstance(meta, dict):
        return None
    jpeg = raw[4 + meta_len :]
    return meta, jpeg
