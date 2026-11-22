package protocol

import "encoding/binary"

const (
	Sync0   = 0xAA
	Sync1   = 0x55
	Version = 0x01
	Tail    = 0xED

	MaxPayload    = 32
	FrameOverhead = 10
	MaxFrameLen   = FrameOverhead + MaxPayload

	InvalidDistance = 0xFFFF
)

const (
	TypeReq uint8 = 0x01
	TypeRsp uint8 = 0x02
	TypeEvt uint8 = 0x03
)

const (
	DevSystem   uint8 = 0x00
	DevChassis  uint8 = 0x01
	DevSteering uint8 = 0x02
	DevSonar    uint8 = 0x03
	DevTracker  uint8 = 0x04
	DevIMU      uint8 = 0x05
)

const (
	CmdSystemStop         uint8 = 0x00
	CmdSystemPing         uint8 = 0x01
	CmdSystemStatus       uint8 = 0x02
	CmdSystemSetMode      uint8 = 0x10
	CmdSystemSetTelemetry uint8 = 0x11
	CmdSystemSetReady     uint8 = 0x12
	CmdSystemReset        uint8 = 0xFF
)

const (
	CmdChassisStop     uint8 = 0x00
	CmdChassisSetDrive uint8 = 0x01
	CmdChassisSetWheel uint8 = 0x02
	CmdChassisSetPID   uint8 = 0x03
	CmdChassisSetLevel uint8 = 0x04
	// 编码器闭环速度环参数。
	CmdChassisSetSpeedPID   uint8 = 0x05
	CmdChassisSetClosedLoop uint8 = 0x06
	CmdChassisSetMaxPulses  uint8 = 0x07
)

const (
	CmdSteeringSetAngle uint8 = 0x01
	CmdSteeringSetPulse uint8 = 0x02
	CmdSteeringCenter   uint8 = 0x03
)

const (
	CmdSonarRead          uint8 = 0x01
	CmdSonarSetServoAngle uint8 = 0x02
)

const (
	CmdTrackerRead uint8 = 0x01
)

const (
	CmdIMUReadYaw  uint8 = 0x01
	CmdIMUResetYaw uint8 = 0x02
)

const (
	EvtTelemetry   uint8 = 0x20
	EvtObstacle    uint8 = 0x21
	EvtModeChanged uint8 = 0x22
	EvtError       uint8 = 0x23
)

const (
	ResultOK       uint8 = 0
	ResultBadFrame uint8 = 1
	ResultBadCmd   uint8 = 2
	ResultBadArg   uint8 = 3
	ResultBusy     uint8 = 4
	ResultNotReady uint8 = 5
)

const (
	FlagReady      uint8 = 1 << 0
	FlagPS2        uint8 = 1 << 1
	FlagAvoiding   uint8 = 1 << 2
	FlagObstacle   uint8 = 1 << 3
	FlagIMU        uint8 = 1 << 4
	FlagLineActive uint8 = 1 << 5
	FlagLink       uint8 = 1 << 6
	FlagError      uint8 = 1 << 7
)

// Packet 是一帧协议数据，Payload 为定长数组以避免堆分配。
type Packet struct {
	Type    uint8
	Dev     uint8
	Cmd     uint8
	Seq     uint8
	Len     uint8
	Payload [MaxPayload]byte
}

// NewPacket 构造数据包，payload 超过 32 字节会被截断。
func NewPacket(typ, dev, cmd, seq uint8, payload []byte) Packet {
	p := Packet{Type: typ, Dev: dev, Cmd: cmd, Seq: seq}
	n := len(payload)
	if n > MaxPayload {
		n = MaxPayload
	}
	p.Len = uint8(n)
	copy(p.Payload[:], payload[:n])
	return p
}

func crc8Update(crc, b byte) byte {
	crc ^= b
	for i := 0; i < 8; i++ {
		if crc&0x80 != 0 {
			crc = (crc << 1) ^ 0x07
		} else {
			crc <<= 1
		}
	}
	return crc
}

// CRC8 计算 CRC-8/ATM（多项式 0x07，初值 0）。
func CRC8(data []byte) byte {
	var crc byte
	for _, b := range data {
		crc = crc8Update(crc, b)
	}
	return crc
}

func packetCRC(p Packet) byte {
	crc := crc8Update(0, Version)
	crc = crc8Update(crc, p.Type)
	crc = crc8Update(crc, p.Dev)
	crc = crc8Update(crc, p.Cmd)
	crc = crc8Update(crc, p.Seq)
	crc = crc8Update(crc, p.Len)
	for i := 0; i < int(p.Len); i++ {
		crc = crc8Update(crc, p.Payload[i])
	}
	return crc
}

// Encode 把数据包写入 dst，返回字节数；dst 太小返回 0。
func (p *Packet) Encode(dst []byte) int {
	if p.Len > MaxPayload {
		return 0
	}
	n := FrameOverhead + int(p.Len)
	if len(dst) < n {
		return 0
	}
	dst[0] = Sync0
	dst[1] = Sync1
	dst[2] = Version
	dst[3] = p.Type
	dst[4] = p.Dev
	dst[5] = p.Cmd
	dst[6] = p.Seq
	dst[7] = p.Len
	copy(dst[8:], p.Payload[:p.Len])
	dst[8+int(p.Len)] = packetCRC(*p)
	dst[9+int(p.Len)] = Tail
	return n
}

const (
	psSync0 = iota
	psSync1
	psVersion
	psType
	psDev
	psCmd
	psSeq
	psLen
	psPayload
	psCRC
	psTail
)

// Parser 是逐字节协议解析器，可在 goroutine 中复用。
type Parser struct {
	state uint8
	pkt   Packet
	idx   int
	crc   byte
}

// NewParser 创建处于帧起始状态的解析器。
func NewParser() *Parser {
	return &Parser{state: psSync0}
}

func (p *Parser) reset(b byte) {
	p.state = psSync0
	if b == Sync0 {
		p.state = psSync1
	}
}

// Feed 输入一个字节；返回完整且校验通过的数据包。
func (p *Parser) Feed(b byte) (Packet, bool) {
	switch p.state {
	case psSync0:
		if b == Sync0 {
			p.state = psSync1
		}
	case psSync1:
		if b == Sync1 {
			p.pkt = Packet{}
			p.state = psVersion
		} else if b != Sync0 {
			p.state = psSync0
		}
	case psVersion:
		if b != Version {
			p.reset(b)
			return Packet{}, false
		}
		p.state = psType
	case psType:
		p.pkt.Type = b
		p.state = psDev
	case psDev:
		p.pkt.Dev = b
		p.state = psCmd
	case psCmd:
		p.pkt.Cmd = b
		p.state = psSeq
	case psSeq:
		p.pkt.Seq = b
		p.state = psLen
	case psLen:
		if b > MaxPayload {
			p.reset(b)
			return Packet{}, false
		}
		p.pkt.Len = b
		p.idx = 0
		if b == 0 {
			p.state = psCRC
		} else {
			p.state = psPayload
		}
	case psPayload:
		p.pkt.Payload[p.idx] = b
		p.idx++
		if p.idx >= int(p.pkt.Len) {
			p.state = psCRC
		}
	case psCRC:
		p.crc = b
		p.state = psTail
	case psTail:
		if b == Tail && p.crc == packetCRC(p.pkt) {
			pkt := p.pkt
			p.state = psSync0
			return pkt, true
		}
		p.reset(b)
	}
	return Packet{}, false
}

// Telemetry 是遥测载荷的 Go 结构。
type Telemetry struct {
	Mode        uint8
	Flags       uint8
	Throttle    int8
	Turn        int8
	DistanceMM  uint16
	IRMask      uint16
	TrackerMask uint16
	YawCentiDeg int16
	SpeedL      int16
	SpeedR      int16
}

// Payload 把遥测编码为 16 字节大端载荷。
func (t Telemetry) Payload() [16]byte {
	var p [16]byte
	p[0] = t.Mode
	p[1] = t.Flags
	p[2] = byte(t.Throttle)
	p[3] = byte(t.Turn)
	binary.BigEndian.PutUint16(p[4:6], t.DistanceMM)
	binary.BigEndian.PutUint16(p[6:8], t.IRMask)
	binary.BigEndian.PutUint16(p[8:10], t.TrackerMask)
	binary.BigEndian.PutUint16(p[10:12], uint16(t.YawCentiDeg))
	binary.BigEndian.PutUint16(p[12:14], uint16(t.SpeedL))
	binary.BigEndian.PutUint16(p[14:16], uint16(t.SpeedR))
	return p
}

// NewTelemetryPacket 构造 EVT/System/Telemetry 帧。
func NewTelemetryPacket(seq uint8, t Telemetry) Packet {
	p := t.Payload()
	return NewPacket(TypeEvt, DevSystem, EvtTelemetry, seq, p[:])
}

// ParseTelemetry 解析 16 字节遥测载荷。
func ParseTelemetry(p Packet) (Telemetry, bool) {
	if p.Len < 16 {
		return Telemetry{}, false
	}
	return Telemetry{
		Mode:        p.Payload[0],
		Flags:       p.Payload[1],
		Throttle:    int8(p.Payload[2]),
		Turn:        int8(p.Payload[3]),
		DistanceMM:  binary.BigEndian.Uint16(p.Payload[4:6]),
		IRMask:      binary.BigEndian.Uint16(p.Payload[6:8]),
		TrackerMask: binary.BigEndian.Uint16(p.Payload[8:10]),
		YawCentiDeg: int16(binary.BigEndian.Uint16(p.Payload[10:12])),
		SpeedL:      int16(binary.BigEndian.Uint16(p.Payload[12:14])),
		SpeedR:      int16(binary.BigEndian.Uint16(p.Payload[14:16])),
	}, true
}
