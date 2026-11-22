// Package protocol implements the frame codec shared by the car firmware and
// the host tools.
//
// Frame layout (all multi-byte payload values are big-endian):
//
//	offset  field    size  notes
//	0       SYNC0    1     0xAA
//	1       SYNC1    1     0x55
//	2       VER      1     0x01
//	3       TYPE     1     0x01 request, 0x02 response, 0x03 event
//	4       DEV      1     device type (see commands.go)
//	5       CMD      1     command (see commands.go)
//	6       SEQ      1     sequence, echoed by responses/telemetry
//	7       LEN      1     payload length 0..32
//	8..     PAYLOAD  LEN
//	N+1     CRC8     1     polynomial 0x07, init 0, over VER..PAYLOAD
//	N+2     TAIL     1     0xED
//
// The package is pure: it does not import machine, time, or unsafe, and the
// frame hot path makes no heap allocations. That keeps it usable both in
// TinyGo firmware and in host-side Go programs.
package protocol

const (
	Sync0   = 0xAA
	Sync1   = 0x55
	Version = 0x01

	TypeReq = 0x01
	TypeRsp = 0x02
	TypeEvt = 0x03

	Tail = 0xED

	MaxPayload = 32
	MaxFrame   = 42 // 8 header + MaxPayload + CRC + Tail
)

const (
	headerLen = 8
	crcPoly   = 0x07
)

// Frame is one protocol frame. Len is the number of valid bytes in Payload.
type Frame struct {
	Type    uint8
	Dev     uint8
	Cmd     uint8
	Seq     uint8
	Len     uint8
	Payload [MaxPayload]byte
}

// NewFrame builds a Frame, copying payload into its fixed array. Payloads
// longer than MaxPayload are truncated.
func NewFrame(typ, dev, cmd, seq uint8, payload []byte) Frame {
	f := Frame{Type: typ, Dev: dev, Cmd: cmd, Seq: seq}
	n := len(payload)
	if n > MaxPayload {
		n = MaxPayload
	}
	f.Len = uint8(n)
	copy(f.Payload[:], payload[:n])
	return f
}

// Encode writes f into dst and returns the number of bytes written. It
// returns 0 when dst is too small or f.Len exceeds MaxPayload. Encode never
// allocates.
func Encode(f Frame, dst []byte) int {
	if f.Len > MaxPayload {
		return 0
	}
	n := int(f.Len)
	total := headerLen + n + 2
	if len(dst) < total {
		return 0
	}
	dst[0] = Sync0
	dst[1] = Sync1
	dst[2] = Version
	dst[3] = f.Type
	dst[4] = f.Dev
	dst[5] = f.Cmd
	dst[6] = f.Seq
	dst[7] = f.Len
	copy(dst[headerLen:headerLen+n], f.Payload[:n])
	dst[headerLen+n] = CRC8(dst[2 : headerLen+n])
	dst[headerLen+n+1] = Tail
	return total
}

// CRC8 computes CRC-8 with polynomial 0x07 and initial value 0, using bit
// operations instead of a lookup table.
func CRC8(data []byte) byte {
	var crc byte
	for _, b := range data {
		crc = crc8Update(crc, b)
	}
	return crc
}

func crc8Update(crc, b byte) byte {
	crc ^= b
	for i := 0; i < 8; i++ {
		if crc&0x80 != 0 {
			crc = crc<<1 ^ crcPoly
		} else {
			crc <<= 1
		}
	}
	return crc
}

// Decoder state-machine states.
const (
	stSync0 uint8 = iota
	stSync1
	stVer
	stType
	stDev
	stCmd
	stSeq
	stLen
	stPayload
	stCRC
	stTail
)

// Decoder is a byte-at-a-time frame decoder. After any validation failure it
// returns to hunting for the AA 55 sync sequence, so a noisy or truncated
// byte stream cannot wedge it. The zero value is ready to use.
type Decoder struct {
	state uint8
	f     Frame
	n     uint8 // payload bytes received so far
	crc   byte  // running CRC over VER..received payload
}

// NewDecoder returns a decoder ready to accept bytes.
func NewDecoder() Decoder {
	return Decoder{}
}

// Feed consumes one byte. It returns (frame, true) when a complete, valid
// frame has been received; otherwise it returns (Frame{}, false). Feed
// never allocates and never panics regardless of the byte value.
func (d *Decoder) Feed(b byte) (Frame, bool) {
	switch d.state {
	case stSync0:
		if b == Sync0 {
			d.state = stSync1
		}
	case stSync1:
		switch b {
		case Sync1:
			d.crc = 0
			d.state = stVer
		case Sync0:
			// Stay armed: handles runs such as AA AA 55.
		default:
			d.state = stSync0
		}
	case stVer:
		if b != Version {
			d.resync(b)
			return Frame{}, false
		}
		d.crc = crc8Update(d.crc, b)
		d.state = stType
	case stType:
		d.f.Type = b
		d.crc = crc8Update(d.crc, b)
		d.state = stDev
	case stDev:
		d.f.Dev = b
		d.crc = crc8Update(d.crc, b)
		d.state = stCmd
	case stCmd:
		d.f.Cmd = b
		d.crc = crc8Update(d.crc, b)
		d.state = stSeq
	case stSeq:
		d.f.Seq = b
		d.crc = crc8Update(d.crc, b)
		d.state = stLen
	case stLen:
		if b > MaxPayload {
			d.resync(b)
			return Frame{}, false
		}
		d.f.Len = b
		d.n = 0
		d.crc = crc8Update(d.crc, b)
		if b == 0 {
			d.state = stCRC
		} else {
			d.state = stPayload
		}
	case stPayload:
		d.f.Payload[d.n] = b
		d.n++
		d.crc = crc8Update(d.crc, b)
		if d.n == d.f.Len {
			d.state = stCRC
		}
	case stCRC:
		if b != d.crc {
			d.resync(b)
			return Frame{}, false
		}
		d.state = stTail
	case stTail:
		if b != Tail {
			d.resync(b)
			return Frame{}, false
		}
		f := d.f
		d.state = stSync0
		return f, true
	}
	return Frame{}, false
}

// resync returns to sync hunting after a validation failure. If the failing
// byte is Sync0 it could be the first byte of the next frame, so it is kept
// as a potential start instead of being discarded.
func (d *Decoder) resync(b byte) {
	if b == Sync0 {
		d.state = stSync1
	} else {
		d.state = stSync0
	}
}
