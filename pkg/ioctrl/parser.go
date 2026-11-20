package ioctrl

const (
	StateIdle = iota
	StateMagic0
	StateReading
)

// Parser 封装了协议解析的状态和缓存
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

func (p *Parser) Feed(b byte) (bool, *Packet) {
	switch p.state {
	case StateIdle:
		if b == Magic0 {
			p.buffer[0] = b
			p.index = 1
			p.state = StateMagic0
		}
	case StateMagic0:
		if b == Magic1 {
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
			xor := checksum(p.buffer[:])
			if xor == p.buffer[PacketLen-2] {
				pkt := &Packet{
					Type: p.buffer[2],
					Cmd:  p.buffer[3],
				}
				copy(pkt.Payload[:], p.buffer[4:PacketLen-2])
				p.Reset()
				return true, pkt
			} else {
				p.Reset()
			}
		}
	}
	return false, nil
}

func checksum(pkt []byte) byte {
	var xor byte
	for i := 2; i < PacketLen-2; i++ {
		xor ^= pkt[i]
	}
	return xor
}
