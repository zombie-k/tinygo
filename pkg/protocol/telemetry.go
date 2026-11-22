package protocol

// Telemetry is the 16-byte payload carried by a System.Telemetry event.
//
//	offset  type  field
//	0       u8    mode
//	1       u8    flags (bit0 armed, bit1 PS2, bit2 avoiding, bit3 obstacle,
//	                    bit4 IMU, bit5 line active, bit6 Link, bit7 failsafe)
//	2       i8    throttle
//	3       i8    turn
//	4-5     u16   distance mm (0xFFFF invalid)
//	6-7     u16   IR mask
//	8-9     u16   line mask (bits 0-4)
//	10-11   i16   yaw, 0.01 degree units
//	12-13   i16   left encoder speed, counts/s (saturated)
//	14-15   i16   right encoder speed, counts/s (saturated)
type Telemetry struct {
	Mode, Flags                  uint8
	Throttle, Turn               int8
	DistanceMM, IRMask, LineMask uint16
	YawCenti, EncL, EncR         int16
}

const telemetryLen = 16

// EncodeTelemetry serializes t into a TypeEvt System.Telemetry frame with the
// given sequence number. It does not allocate.
func EncodeTelemetry(t Telemetry, seq uint8) Frame {
	var p [telemetryLen]byte
	p[0] = t.Mode
	p[1] = t.Flags
	p[2] = byte(t.Throttle)
	p[3] = byte(t.Turn)
	p[4] = byte(t.DistanceMM >> 8)
	p[5] = byte(t.DistanceMM)
	p[6] = byte(t.IRMask >> 8)
	p[7] = byte(t.IRMask)
	p[8] = byte(t.LineMask >> 8)
	p[9] = byte(t.LineMask)
	p[10] = byte(uint16(t.YawCenti) >> 8)
	p[11] = byte(t.YawCenti)
	p[12] = byte(uint16(t.EncL) >> 8)
	p[13] = byte(t.EncL)
	p[14] = byte(uint16(t.EncR) >> 8)
	p[15] = byte(t.EncR)
	return NewFrame(TypeEvt, DevSystem, CmdEvtTelemetry, seq, p[:])
}

// DecodeTelemetry parses a telemetry frame. It returns false unless the frame
// carries exactly 16 payload bytes.
func DecodeTelemetry(f Frame) (Telemetry, bool) {
	if f.Len != telemetryLen {
		return Telemetry{}, false
	}
	p := f.Payload[:telemetryLen]
	return Telemetry{
		Mode:       p[0],
		Flags:      p[1],
		Throttle:   int8(p[2]),
		Turn:       int8(p[3]),
		DistanceMM: uint16(p[4])<<8 | uint16(p[5]),
		IRMask:     uint16(p[6])<<8 | uint16(p[7]),
		LineMask:   uint16(p[8])<<8 | uint16(p[9]),
		YawCenti:   int16(uint16(p[10])<<8 | uint16(p[11])),
		EncL:       int16(uint16(p[12])<<8 | uint16(p[13])),
		EncR:       int16(uint16(p[14])<<8 | uint16(p[15])),
	}, true
}
