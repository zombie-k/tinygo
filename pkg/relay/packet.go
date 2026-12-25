// Package relay 提供跨全栈通用的 UDP 多通道分片/重组、带 req_id 的控制信令与紧凑二进制媒体帧。
//
// 常量唯一真相源：pkg/protocol/schema.json -> generated_gen.go（由 scripts/gen-protocol.py 生成）。
// 依赖 DAG：vision/detect <- vision/follow <- pkg/relay（严格无环）。
package relay

import (
	"encoding/binary"
	"errors"
)

// Channel 标识同一 UDP 端口上的逻辑通道（与 generated_gen.go 中的 Chan* uint8 常量同类型）。
type Channel = uint8

// MaxPacketBytes 是单次 UDP 报文读取缓冲上限（14B 头 + 1472B 以太网 UDP 净荷）。
const MaxPacketBytes = HeaderLen + 1472

var (
	ErrBadPacket      = errors.New("relay: invalid packet header")
	ErrUnsupportedVer = errors.New("relay: unsupported protocol version")
	ErrFrameTooLarge  = errors.New("relay: frame exceeds max size")
)

// Packet 是解码后的单个 UDP 分片零拷贝视图。
type Packet struct {
	Channel     Channel
	FrameID     uint32
	ChunkIdx    uint16
	TotalChunks uint16
	Payload     []byte
}

// EncodeChunkInto 将单个分片写入可复用缓冲 dst（必要时扩容），返回本次实际写入切片。
// payload 超过 uint16 上限（65535）时返回 nil。
func EncodeChunkInto(dst []byte, ch Channel, frameID uint32, chunkIdx, totalChunks uint16, payload []byte) []byte {
	if len(payload) > 0xFFFF {
		return nil
	}
	need := HeaderLen + len(payload)
	if cap(dst) < need {
		dst = make([]byte, need)
	} else {
		dst = dst[:need]
	}
	dst[0] = Magic0
	dst[1] = Magic1
	dst[2] = Version
	dst[3] = ch
	binary.BigEndian.PutUint32(dst[4:8], frameID)
	binary.BigEndian.PutUint16(dst[8:10], chunkIdx)
	binary.BigEndian.PutUint16(dst[10:12], totalChunks)
	binary.BigEndian.PutUint16(dst[12:14], uint16(len(payload)))
	copy(dst[HeaderLen:], payload)
	return dst
}

// EncodeChunk 分配并返回封装好的单分片 UDP 报文。
func EncodeChunk(ch Channel, frameID uint32, chunkIdx, totalChunks uint16, payload []byte) []byte {
	return EncodeChunkInto(nil, ch, frameID, chunkIdx, totalChunks, payload)
}

// DecodeChunk 解析单个 UDP 分片报文（Payload 零拷贝指向 raw 内部）。
func DecodeChunk(raw []byte) (Packet, error) {
	if len(raw) < HeaderLen || raw[0] != Magic0 || raw[1] != Magic1 {
		return Packet{}, ErrBadPacket
	}
	if raw[2] != Version {
		return Packet{}, ErrUnsupportedVer
	}
	ch := raw[3]
	if ch < ChanProtoTx || ch > ChanMediaFrame {
		return Packet{}, ErrBadPacket
	}
	frameID := binary.BigEndian.Uint32(raw[4:8])
	chunkIdx := binary.BigEndian.Uint16(raw[8:10])
	totalChunks := binary.BigEndian.Uint16(raw[10:12])
	plen := int(binary.BigEndian.Uint16(raw[12:14]))
	if totalChunks == 0 || int(totalChunks) > MaxChunks || chunkIdx >= totalChunks || len(raw) < HeaderLen+plen {
		return Packet{}, ErrBadPacket
	}
	return Packet{
		Channel:     ch,
		FrameID:     frameID,
		ChunkIdx:    chunkIdx,
		TotalChunks: totalChunks,
		Payload:     raw[HeaderLen : HeaderLen+plen],
	}, nil
}

// SplitInto 将逻辑载荷按 mtu 切片并复用 dst 中的底层分片缓冲，显著降低高频发送 GC 压力。
func SplitInto(dst [][]byte, ch Channel, frameID uint32, payload []byte, mtu int) ([][]byte, error) {
	if len(payload) > MaxFrameBytes {
		return nil, ErrFrameTooLarge
	}
	if mtu <= 0 {
		mtu = DefaultMTU
	}
	if mtu > 0xFFFF {
		return nil, ErrFrameTooLarge
	}
	if len(payload) == 0 {
		if cap(dst) < 1 {
			dst = make([][]byte, 1)
		} else {
			dst = dst[:1]
		}
		dst[0] = EncodeChunkInto(dst[0], ch, frameID, 0, 1, nil)
		return dst, nil
	}
	total := (len(payload) + mtu - 1) / mtu
	if total > MaxChunks || total > 0xFFFF {
		return nil, ErrFrameTooLarge
	}
	if cap(dst) < total {
		grown := make([][]byte, total)
		copy(grown, dst[:cap(dst)])
		dst = grown
	} else {
		dst = dst[:total]
	}
	for i := 0; i < total; i++ {
		start := i * mtu
		end := min(start+mtu, len(payload))
		dst[i] = EncodeChunkInto(dst[i], ch, frameID, uint16(i), uint16(total), payload[start:end])
	}
	return dst, nil
}

// Split 将一帧逻辑载荷按 mtu 切成 1..N 个完整 UDP 分片报文。
func Split(ch Channel, frameID uint32, payload []byte, mtu int) ([][]byte, error) {
	return SplitInto(nil, ch, frameID, payload, mtu)
}
