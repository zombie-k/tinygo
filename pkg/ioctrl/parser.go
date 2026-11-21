package ioctrl

const (
	StateIdle = iota
	StateMagic0
	StateReading
)

// Parser 字节流帧同步。接受 Magic1 / Magic1Resp / Magic1Err。
type Parser struct {
	state  uint8
	buffer [PacketLen]byte
	index  int
}

func NewParser() *Parser {
	return &Parser{state: StateIdle}
}

func (p *Parser) Reset() {
	p.state = StateIdle
	p.index = 0
}

func isMagic1(b byte) bool {
	return b == Magic1 || b == Magic1Resp || b == Magic1Err
}

func (p *Parser) Feed(b byte) (bool, *Packet) {
	switch p.state {
	case StateIdle:
		if b == Magic0 {
			p.buffer[0] = b
			p.index = 1
			p.state = StateMagic0
		}
	case StateMagic0:
		if isMagic1(b) {
			p.buffer[1] = b
			p.index = 2
			p.state = StateReading
		} else if b == Magic0 {
			p.state = StateMagic0
		} else {
			p.state = StateIdle
		}
	case StateReading:
		p.buffer[p.index] = b
		p.index++
		if p.index >= PacketLen {
			if b != EOF {
				p.Reset()
				return false, nil
			}
			if checksum(p.buffer[:]) == p.buffer[PacketLen-2] {
				pkt := &Packet{
					Dir:  p.buffer[1],
					Type: p.buffer[2],
					Cmd:  p.buffer[3],
				}
				copy(pkt.Payload[:], p.buffer[4:PacketLen-2])
				p.Reset()
				return true, pkt
			}
			p.Reset()
		}
	}
	return false, nil
}

// checksum：XOR buf[2:20]（Type+Cmd+Payload），不含 Magic/Checksum/EOF。
func checksum(pkt []byte) byte {
	var xor byte
	for i := 2; i < PacketLen-2; i++ {
		xor ^= pkt[i]
	}
	return xor
}
