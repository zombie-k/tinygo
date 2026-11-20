package ioctrl

import (
	"encoding/binary"
)

// --- 4. 数据包结构 ---
type Packet struct {
	Type    uint8
	Cmd     uint8
	Payload [16]byte
}

var (
	telemetryPacket = Packet{
		Type:    DevSensorTelemetry,
		Cmd:     CmdReadStatus,
		Payload: [16]byte{},
	}
)

func NewTelemetryPacket(val1, val2, val3, val4 uint16, sensors uint32, reserved uint32) Packet {
	p := telemetryPacket
	// 序列化 Payload
	binary.BigEndian.PutUint16(p.Payload[0:2], val1)
	binary.BigEndian.PutUint16(p.Payload[2:4], val2)
	binary.BigEndian.PutUint16(p.Payload[4:6], val3)
	binary.BigEndian.PutUint16(p.Payload[6:8], val4)

	binary.BigEndian.PutUint32(p.Payload[8:12], sensors)
	binary.BigEndian.PutUint32(p.Payload[12:16], reserved)

	return p
}

func (p *Packet) Serialize() []byte {
	buf := make([]byte, PacketLen)
	buf[0] = Magic0
	buf[1] = Magic1Resp
	buf[2] = p.Type
	buf[3] = p.Cmd
	copy(buf[4:20], p.Payload[:])

	buf[PacketLen-2] = checksum(buf[:])
	buf[PacketLen-1] = EOF
	return buf
}

type UserDefineResult struct {
	Val1     uint16
	Val2     uint16
	Val3     uint16
	Val4     uint16
	Sensors  uint32
	Reserved uint32
}

func UnmarshalUserDefine(payload []byte) UserDefineResult {
	// 简单的边界检查防止 panic
	if len(payload) < 16 {
		return UserDefineResult{}
	}
	return UserDefineResult{
		Val1:     binary.BigEndian.Uint16(payload[0:2]),
		Val2:     binary.BigEndian.Uint16(payload[2:4]),
		Val3:     binary.BigEndian.Uint16(payload[4:6]),
		Val4:     binary.BigEndian.Uint16(payload[6:8]),
		Sensors:  binary.BigEndian.Uint32(payload[8:12]),
		Reserved: binary.BigEndian.Uint32(payload[12:16]),
	}
}
