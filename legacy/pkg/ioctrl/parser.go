package ioctrl

const (
	STATE_IDLE = iota
	STATE_MAGIC0
	STATE_READING
)

// Parser 封装了协议解析的状态和缓存
type Parser struct {
	state  uint8
	buffer [PACKET_LEN]byte
	index  int
}

func NewParser() *Parser {
	return &Parser{state: STATE_IDLE}
}

func (p *Parser) Reset() {
	p.state = STATE_IDLE
	p.index = 0
}

func (p *Parser) Feed(b byte) (bool, *Packet) {
	switch p.state {
	case STATE_IDLE:
		if b == MAGIC0 {
			p.buffer[0] = b
			p.index = 1
			p.state = STATE_MAGIC0
		}
	case STATE_MAGIC0:
		if b == MAGIC1 {
			p.buffer[1] = b
			p.index = 2
			p.state = STATE_READING
		} else if b == MAGIC0 {
			p.state = STATE_MAGIC0
		} else {
			p.state = STATE_IDLE
		}
	case STATE_READING:
		p.buffer[p.index] = b
		p.index++
		if p.index >= PACKET_LEN {
			if b != EOF {
				p.Reset()
				return false, nil
			}
			xor := checksum(p.buffer[:])
			if xor == p.buffer[PACKET_LEN-2] {
				pkt := &Packet{
					Type: p.buffer[2],
					Cmd:  p.buffer[3],
				}
				copy(pkt.Payload[:], p.buffer[4:PACKET_LEN-2])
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
	for i := 2; i < PACKET_LEN-2; i++ {
		xor ^= pkt[i]
	}
	return xor
}
