package ioctrl

import (
	"encoding/binary"
)

// Packet 一帧业务内容（方向在 Dir / Serialize* 时写入 Magic1）。
type Packet struct {
	Dir     uint8 // Magic1 / Magic1Resp / Magic1Err
	Type    uint8
	Cmd     uint8
	Payload [PayloadSize]byte
}

// Telemetry 遥测业务字段（与线路 Payload v1 一一对应）。
type Telemetry struct {
	DistMM      uint16
	YawCenti    int16
	EncLeft     int16
	EncRight    int16
	DigitalMask uint32
	Flags       uint16
	Seq         uint16
	Layout      uint8 // 解码时填充；编码时由 NewTelemetryPacket 写入 Flags 低 4 位
}

// NewTelemetryPacket 构造设备→主机推送帧（AB + TeleCmdPush）。
func NewTelemetryPacket(t Telemetry) Packet {
	var p Packet
	p.Dir = Magic1Resp
	p.Type = DevSensorTelemetry
	p.Cmd = TeleCmdPush

	flags := t.Flags
	flags = (flags &^ FlagLayoutMask) | ((TeleLayoutV1 & 0xF) << FlagLayoutShift)

	binary.BigEndian.PutUint16(p.Payload[0:2], t.DistMM)
	binary.BigEndian.PutUint16(p.Payload[2:4], uint16(t.YawCenti))
	binary.BigEndian.PutUint16(p.Payload[4:6], uint16(t.EncLeft))
	binary.BigEndian.PutUint16(p.Payload[6:8], uint16(t.EncRight))
	binary.BigEndian.PutUint32(p.Payload[8:12], t.DigitalMask)
	binary.BigEndian.PutUint16(p.Payload[12:14], flags)
	binary.BigEndian.PutUint16(p.Payload[14:16], t.Seq)
	return p
}

func UnmarshalTelemetry(payload []byte) Telemetry {
	if len(payload) < PayloadSize {
		return Telemetry{}
	}
	flags := binary.BigEndian.Uint16(payload[12:14])
	return Telemetry{
		DistMM:      binary.BigEndian.Uint16(payload[0:2]),
		YawCenti:    int16(binary.BigEndian.Uint16(payload[2:4])),
		EncLeft:     int16(binary.BigEndian.Uint16(payload[4:6])),
		EncRight:    int16(binary.BigEndian.Uint16(payload[6:8])),
		DigitalMask: binary.BigEndian.Uint32(payload[8:12]),
		Flags:       flags,
		Seq:         binary.BigEndian.Uint16(payload[14:16]),
		Layout:      uint8((flags & FlagLayoutMask) >> FlagLayoutShift),
	}
}

// Serialize 按 p.Dir 输出整帧；Dir==0 时默认 Response(AB)。
func (p *Packet) Serialize() []byte {
	dir := p.Dir
	if dir == 0 {
		dir = Magic1Resp
	}
	return p.serialize(dir)
}

// SerializeRequest Host→Device（AA）。
func (p *Packet) SerializeRequest() []byte {
	return p.serialize(Magic1)
}

func (p *Packet) serialize(dir uint8) []byte {
	buf := make([]byte, PacketLen)
	buf[0] = Magic0
	buf[1] = dir
	buf[2] = p.Type
	buf[3] = p.Cmd
	copy(buf[4:20], p.Payload[:])
	buf[PacketLen-2] = checksum(buf)
	buf[PacketLen-1] = EOF
	return buf
}

// --- 命令构造 ---

func NewServoSetAngle(channel uint8, angle uint16) Packet {
	var p Packet
	p.Dir = Magic1
	p.Type = DevServo
	p.Cmd = ServoCmdSetAngle
	binary.BigEndian.PutUint16(p.Payload[0:2], uint16(channel))
	binary.BigEndian.PutUint16(p.Payload[2:4], angle)
	return p
}

func ParseServoSetAngle(payload []byte) (channel uint8, angle uint16) {
	if len(payload) < 4 {
		return 0, 0
	}
	channel = uint8(binary.BigEndian.Uint16(payload[0:2]))
	angle = binary.BigEndian.Uint16(payload[2:4])
	return
}

func NewMotorSetSpeed(left, right int16) Packet {
	var p Packet
	p.Dir = Magic1
	p.Type = DevMotor
	p.Cmd = MotorCmdSetSpeed
	binary.BigEndian.PutUint16(p.Payload[0:2], uint16(left))
	binary.BigEndian.PutUint16(p.Payload[2:4], uint16(right))
	return p
}

func NewMotorArcade(throttle, turn int16) Packet {
	var p Packet
	p.Dir = Magic1
	p.Type = DevMotor
	p.Cmd = MotorCmdSetArcadeDrive
	binary.BigEndian.PutUint16(p.Payload[0:2], uint16(throttle))
	binary.BigEndian.PutUint16(p.Payload[2:4], uint16(turn))
	return p
}

func ParseI16Pair(payload []byte) (a, b int16) {
	if len(payload) < 4 {
		return 0, 0
	}
	a = int16(binary.BigEndian.Uint16(payload[0:2]))
	b = int16(binary.BigEndian.Uint16(payload[2:4]))
	return
}
