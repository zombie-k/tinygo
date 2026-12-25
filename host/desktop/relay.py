"""UDP Relay v2 协议层（零外部依赖，与 Go 侧 pkg/relay 逐字节对齐）。

线程与依赖约定：
  - 纯标准库实现，编解码函数无状态线程安全；Reassembler 由单接收线程独占调用。

14 字节大端分片帧头：
  [0..1]   Magic       = 0xCA 0xFE (RELAY_MAGIC0/1)
  [2]      Version     = 0x02      (RELAY_VERSION)
  [3]      Channel     = 1..5      (PROTO_TX / PROTO_RX / AGENT_CMD / AGENT_RSP / MEDIA_FRAME)
  [4..7]   FrameID     = uint32 BE
  [8..9]   ChunkIdx    = uint16 BE
  [10..11] TotalChunks = uint16 BE
  [12..13] PayloadLen  = uint16 BE

MEDIA_FRAME 紧凑二进制载荷（与 pkg/relay/media.go 严格一致）：
  [u16 meta_len BE][meta_json UTF-8][u8 tel_len=0|24][24B binary telemetry][jpeg_bytes]

常量全部由 protocol_gen.py（源自 pkg/protocol/schema.json）唯一提供。
"""
from __future__ import annotations

import json
import struct
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import protocol as proto
from protocol_gen import (
    OWNER_PC,
    OWNER_VISION,
    OP_GET_STATE,
    OP_RESET_TRACKER,
    OP_SET_OWNER,
    OP_SET_VISION,
    OP_SUBSCRIBE,
    OP_UNSUBSCRIBE,
    RELAY_CHAN_AGENT_CMD,
    RELAY_CHAN_AGENT_RSP,
    RELAY_CHAN_MEDIA_FRAME,
    RELAY_CHAN_PROTO_RX,
    RELAY_CHAN_PROTO_TX,
    RELAY_DEFAULT_MTU,
    RELAY_HEADER_LEN,
    RELAY_MAGIC0,
    RELAY_MAGIC1,
    RELAY_MAX_CHUNKS,
    RELAY_MAX_FRAME_BYTES,
    RELAY_VERSION,
    TELEMETRY_LEN,
    VISION_DETECT,
    VISION_OFF,
    VISION_STREAM,
    VISION_TRACK,
)

HEADER_FMT = ">BBBB I H H H"
assert struct.calcsize(HEADER_FMT) == RELAY_HEADER_LEN
MAX_PACKET_BYTES = RELAY_HEADER_LEN + 1472


@dataclass
class Packet:
    """单个 UDP 分片报文视图。"""

    channel: int
    frame_id: int
    chunk_idx: int
    total_chunks: int
    payload: bytes


@dataclass
class MediaFrame:
    """解码后的紧凑媒体帧：JSON 元数据 + 可选 24B 二进制遥测字典 + 可选 JPEG 字节。"""

    meta: Dict[str, Any]
    telemetry: Optional[Dict[str, Any]]
    jpeg: bytes


@dataclass
class ReassemblerStats:
    """分片重组器运行统计（与 pkg/relay/reassembler.go 对齐）。"""

    completed: int = 0
    dropped_timeout: int = 0
    dropped_evicted: int = 0
    dropped_stale_media: int = 0
    dropped_malformed: int = 0


def encode_chunk(channel: int, frame_id: int, chunk_idx: int, total_chunks: int, payload: bytes) -> bytes:
    """封装单个 Relay v2 分片报文。"""
    if len(payload) > 0xFFFF:
        raise ValueError("chunk payload exceeds uint16")
    header = struct.pack(
        HEADER_FMT,
        RELAY_MAGIC0,
        RELAY_MAGIC1,
        RELAY_VERSION,
        channel & 0xFF,
        frame_id & 0xFFFFFFFF,
        chunk_idx & 0xFFFF,
        total_chunks & 0xFFFF,
        len(payload) & 0xFFFF,
    )
    return header + payload


def decode_chunk(raw: bytes) -> Optional[Packet]:
    """解析单个 Relay v2 分片报文；魔数、版本、通道或长度非法时返回 None。"""
    if len(raw) < RELAY_HEADER_LEN:
        return None
    m0, m1, ver, ch, fid, cidx, total, plen = struct.unpack_from(HEADER_FMT, raw, 0)
    if m0 != RELAY_MAGIC0 or m1 != RELAY_MAGIC1 or ver != RELAY_VERSION:
        return None
    if ch < RELAY_CHAN_PROTO_TX or ch > RELAY_CHAN_MEDIA_FRAME:
        return None
    if total == 0 or total > RELAY_MAX_CHUNKS or cidx >= total or len(raw) < RELAY_HEADER_LEN + plen:
        return None
    return Packet(
        channel=ch,
        frame_id=fid,
        chunk_idx=cidx,
        total_chunks=total,
        payload=raw[RELAY_HEADER_LEN : RELAY_HEADER_LEN + plen],
    )


def split_chunks(channel: int, frame_id: int, payload: bytes, mtu: int = RELAY_DEFAULT_MTU) -> List[bytes]:
    """将逻辑载荷按 mtu 切成 1..N 个 Relay v2 分片报文。"""
    if len(payload) > RELAY_MAX_FRAME_BYTES:
        raise ValueError("frame exceeds RELAY_MAX_FRAME_BYTES")
    if mtu <= 0:
        mtu = RELAY_DEFAULT_MTU
    if mtu > 0xFFFF:
        raise ValueError("mtu exceeds uint16")
    if not payload:
        return [encode_chunk(channel, frame_id, 0, 1, b"")]
    total = (len(payload) + mtu - 1) // mtu
    if total > RELAY_MAX_CHUNKS or total > 0xFFFF:
        raise ValueError("frame requires too many chunks")
    return [
        encode_chunk(channel, frame_id, i, total, payload[i * mtu : (i + 1) * mtu])
        for i in range(total)
    ]


def _frame_id_not_newer(fid: int, last: int) -> bool:
    """回绕安全的 uint32 单调序判断：fid <= last 时返回 True。"""
    diff = (fid - last) & 0xFFFFFFFF
    return diff == 0 or diff >= 0x80000000


class Reassembler:
    """容错多槽位分片重组器（含 MEDIA_FRAME 单调 FrameID 防乱序回放与统计）。"""

    def __init__(self, max_slots: int = 4, timeout_s: float = 0.25) -> None:
        self._max_slots = max(2, int(max_slots))
        self._timeout_s = float(timeout_s) if timeout_s > 0 else 0.25
        self._slots: Dict[Tuple[int, int], Dict[str, Any]] = {}
        self._has_media_fid = False
        self._last_media_fid = 0
        self.stats = ReassemblerStats()

    def _accept_media_fid(self, fid: int) -> None:
        self._has_media_fid = True
        self._last_media_fid = fid
        stale = [
            k for k in self._slots
            if k[0] == RELAY_CHAN_MEDIA_FRAME and _frame_id_not_newer(k[1], fid)
        ]
        for k in stale:
            del self._slots[k]
            self.stats.dropped_stale_media += 1

    def feed(self, pkt: Packet, now: Optional[float] = None) -> Optional[bytes]:
        """喂入一个分片；全部收齐时返回完整逻辑载荷，否则返回 None。"""
        if (
            pkt.total_chunks <= 0
            or pkt.total_chunks > RELAY_MAX_CHUNKS
            or pkt.chunk_idx < 0
            or pkt.chunk_idx >= pkt.total_chunks
        ):
            self.stats.dropped_malformed += 1
            return None

        if pkt.channel == RELAY_CHAN_MEDIA_FRAME and self._has_media_fid and _frame_id_not_newer(pkt.frame_id, self._last_media_fid):
            self.stats.dropped_stale_media += 1
            return None

        if pkt.total_chunks == 1:
            if len(pkt.payload) > RELAY_MAX_FRAME_BYTES:
                self.stats.dropped_malformed += 1
                return None
            self.stats.completed += 1
            if pkt.channel == RELAY_CHAN_MEDIA_FRAME:
                self._accept_media_fid(pkt.frame_id)
            return pkt.payload

        ts = time.monotonic() if now is None else float(now)
        expired = [k for k, s in self._slots.items() if ts - s["ts"] > self._timeout_s]
        for k in expired:
            del self._slots[k]
            self.stats.dropped_timeout += 1

        key = (pkt.channel, pkt.frame_id)
        slot = self._slots.get(key)
        if slot is None:
            if len(self._slots) >= self._max_slots:
                oldest_key = min(self._slots.items(), key=lambda kv: kv[1]["ts"])[0]
                del self._slots[oldest_key]
                self.stats.dropped_evicted += 1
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
            self.stats.dropped_malformed += 1
            return None

        if slot["chunks"][pkt.chunk_idx] is None:
            slot["ts"] = ts
            if slot["bytes"] + len(pkt.payload) > RELAY_MAX_FRAME_BYTES:
                del self._slots[key]
                self.stats.dropped_malformed += 1
                return None
            slot["chunks"][pkt.chunk_idx] = pkt.payload
            slot["received"] += 1
            slot["bytes"] += len(pkt.payload)

        if slot["received"] < slot["total"]:
            return None

        data = b"".join(slot["chunks"])
        del self._slots[key]
        self.stats.completed += 1
        if pkt.channel == RELAY_CHAN_MEDIA_FRAME:
            self._accept_media_fid(pkt.frame_id)
        return data


def encode_media_frame(
    meta: Dict[str, Any],
    *,
    telemetry_bytes: bytes = b"",
    jpeg: bytes = b"",
) -> bytes:
    """按 Relay v2 紧凑格式编码媒体帧：[u16 meta_len][meta_json][u8 tel_len=0|24][24B tel][jpeg]。"""
    meta_bytes = json.dumps(meta, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    if len(meta_bytes) == 0 or len(meta_bytes) > 0xFFFF:
        raise ValueError("meta_json length must be in 1..65535")
    if len(telemetry_bytes) not in (0, TELEMETRY_LEN):
        raise ValueError(f"telemetry_bytes must be 0 or {TELEMETRY_LEN} bytes")
    total = 2 + len(meta_bytes) + 1 + len(telemetry_bytes) + len(jpeg)
    if total > RELAY_MAX_FRAME_BYTES:
        raise ValueError("media frame exceeds RELAY_MAX_FRAME_BYTES")
    return struct.pack(">H", len(meta_bytes)) + meta_bytes + bytes([len(telemetry_bytes)]) + telemetry_bytes + jpeg


def decode_media_frame(raw: bytes) -> Optional[MediaFrame]:
    """按 Relay v2 紧凑格式解码媒体帧：[u16 meta_len][meta_json][u8 tel_len=0|24][24B tel][jpeg]。"""
    if len(raw) < 3:
        return None
    (meta_len,) = struct.unpack_from(">H", raw, 0)
    if meta_len == 0 or 2 + meta_len + 1 > len(raw):
        return None
    try:
        meta = json.loads(raw[2 : 2 + meta_len].decode("utf-8"))
    except Exception:
        return None
    if not isinstance(meta, dict):
        return None

    tel_len_off = 2 + meta_len
    tel_len = raw[tel_len_off]
    tel_start = tel_len_off + 1
    if tel_start + tel_len > len(raw):
        return None

    telemetry: Optional[Dict[str, Any]] = None
    if tel_len == TELEMETRY_LEN:
        telemetry = proto.decode_telemetry(raw[tel_start : tel_start + tel_len])
        if telemetry is None:
            return None
    elif tel_len != 0:
        return None

    jpeg = raw[tel_start + tel_len :]
    return MediaFrame(meta=meta, telemetry=telemetry, jpeg=jpeg)


__all__ = [
    "HEADER_FMT",
    "MAX_PACKET_BYTES",
    "MediaFrame",
    "OWNER_PC",
    "OWNER_VISION",
    "OP_GET_STATE",
    "OP_RESET_TRACKER",
    "OP_SET_OWNER",
    "OP_SET_VISION",
    "OP_SUBSCRIBE",
    "OP_UNSUBSCRIBE",
    "Packet",
    "RELAY_CHAN_AGENT_CMD",
    "RELAY_CHAN_AGENT_RSP",
    "RELAY_CHAN_MEDIA_FRAME",
    "RELAY_CHAN_PROTO_RX",
    "RELAY_CHAN_PROTO_TX",
    "RELAY_DEFAULT_MTU",
    "RELAY_HEADER_LEN",
    "RELAY_MAGIC0",
    "RELAY_MAGIC1",
    "RELAY_MAX_CHUNKS",
    "RELAY_MAX_FRAME_BYTES",
    "RELAY_VERSION",
    "Reassembler",
    "ReassemblerStats",
    "VISION_DETECT",
    "VISION_OFF",
    "VISION_STREAM",
    "VISION_TRACK",
    "decode_chunk",
    "decode_media_frame",
    "encode_chunk",
    "encode_media_frame",
    "split_chunks",
]
