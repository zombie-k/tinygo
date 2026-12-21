// Package relay 提供跨固件（akeman / arcade / tt / follow）通用的车端中继 UDP 协议层：
//   - 单端口多通道 UDP 复用与分片重组（14 字节头：Magic/Ver/Channel/FrameID/ChunkIdx/TotalChunks/Len）；
//   - 同步媒体帧编解码：[4B metaLen][JSON Meta][原始 JPEG 字节]，零 Base64 膨胀；
//   - 车端控制面信令（AGENT_CMD / AGENT_RSP）：订阅保活、控制权仲裁（pc/vision）、视觉参数在线调节。
//
// 本包仅依赖 Go 标准库与 pkg/protocol，不引入 OpenCV、网络 IO 或 GUI，
// 可同时用于树莓派 edge/agent、Go 客户端（pkg/transport）与单测。
package relay

import (
	"encoding/binary"
	"errors"
)

const (
	Magic0 byte = 0xCA
	Magic1 byte = 0xFE

	Version byte = 0x01

	// HeaderLen 是单个 UDP 分片头的固定字节数。
	HeaderLen = 14

	// DefaultMTU 是单片最大载荷字节数（1200 + 14 + 28 IP/UDP <= 1242B，远低于 1500 以太网/Wi-Fi MTU，防 IP 分片）。
	DefaultMTU = 1200

	// MaxPacketBytes 是单个 UDP 报文读取缓冲上限。
	MaxPacketBytes = HeaderLen + 1472

	// MaxFrameBytes 是重组后的单逻辑帧最大字节数（2MB，足够承载高清 JPEG + Meta，防恶意巨包 OOM）。
	MaxFrameBytes = 2 << 20

	// MaxChunks 是单逻辑帧允许的最大分片数（防 14B 恶意报文声明 TotalChunks=65535 引发内存放大 OOM）。
	MaxChunks = 2048
)

// Channel 标识同一 UDP 端口上的逻辑通道。
type Channel uint8

const (
	// ChanProtoTx 为 PC -> 树莓派的原始 pkg/protocol 帧透传（AA 55 ... ED）。
	ChanProtoTx Channel = 0x01
	// ChanProtoRx 为 树莓派 -> PC 的原始 pkg/protocol 帧回传（RSP / EVT 遥测）。
	ChanProtoRx Channel = 0x02
	// ChanAgentCmd 为 PC -> 树莓派的中枢控制信令（JSON：订阅、切换控制权、调参）。
	ChanAgentCmd Channel = 0x03
	// ChanAgentRsp 为 树莓派 -> PC 的中枢状态回显（JSON）。
	ChanAgentRsp Channel = 0x04
	// ChanMediaFrame 为 树莓派 -> PC 的同步媒体帧（[4B metaLen][JSON Meta][可选原始 JPEG]）。
	ChanMediaFrame Channel = 0x05
)

var (
	ErrBadPacket      = errors.New("relay: invalid packet header")
	ErrUnsupportedVer = errors.New("relay: unsupported protocol version")
	ErrFrameTooLarge  = errors.New("relay: frame exceeds max size")
)

// Packet 是解码后的单个 UDP 分片视图。
type Packet struct {
	Channel     Channel
	FrameID     uint32
	ChunkIdx    uint16
	TotalChunks uint16
	Payload     []byte
}

// EncodeChunk 将单个分片封装为 14 字节头 + payload。
// payload 超过 uint16 上限（65535）时返回 nil，避免长度字段静默回绕。
func EncodeChunk(ch Channel, frameID uint32, chunkIdx, totalChunks uint16, payload []byte) []byte {
	if len(payload) > 0xFFFF {
		return nil
	}
	buf := make([]byte, HeaderLen+len(payload))
	buf[0] = Magic0
	buf[1] = Magic1
	buf[2] = Version
	buf[3] = byte(ch)
	binary.BigEndian.PutUint32(buf[4:8], frameID)
	binary.BigEndian.PutUint16(buf[8:10], chunkIdx)
	binary.BigEndian.PutUint16(buf[10:12], totalChunks)
	binary.BigEndian.PutUint16(buf[12:14], uint16(len(payload)))
	copy(buf[HeaderLen:], payload)
	return buf
}

// DecodeChunk 解析单个 UDP 报文。返回零拷贝切片指向 raw 内部。
func DecodeChunk(raw []byte) (Packet, error) {
	if len(raw) < HeaderLen {
		return Packet{}, ErrBadPacket
	}
	if raw[0] != Magic0 || raw[1] != Magic1 {
		return Packet{}, ErrBadPacket
	}
	if raw[2] != Version {
		return Packet{}, ErrUnsupportedVer
	}
	ch := Channel(raw[3])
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

// Split 将一帧逻辑载荷按 mtu 切成 1..N 个完整 UDP 分片报文。
func Split(ch Channel, frameID uint32, payload []byte, mtu int) ([][]byte, error) {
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
		return [][]byte{EncodeChunk(ch, frameID, 0, 1, nil)}, nil
	}
	total := (len(payload) + mtu - 1) / mtu
	if total > MaxChunks || total > 0xFFFF {
		return nil, ErrFrameTooLarge
	}
	out := make([][]byte, total)
	for i := 0; i < total; i++ {
		start := i * mtu
		end := start + mtu
		if end > len(payload) {
			end = len(payload)
		}
		out[i] = EncodeChunk(ch, frameID, uint16(i), uint16(total), payload[start:end])
	}
	return out, nil
}
