package link

import (
	"errors"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"go.bug.st/serial"
)

// ErrTimeout 表示在给定时间内没有收到数据包。
var ErrTimeout = errors.New("timeout")

type Client struct {
	port    serial.Port
	parser  *protocol.Parser
	pending []protocol.Packet
}

func Open(portName string, baud int) (*Client, error) {
	port, err := serial.Open(portName, &serial.Mode{
		BaudRate: baud,
		DataBits: 8,
		Parity:   serial.NoParity,
		StopBits: serial.OneStopBit,
	})
	if err != nil {
		return nil, err
	}
	if err := port.SetReadTimeout(50 * time.Millisecond); err != nil {
		port.Close()
		return nil, err
	}
	return &Client{port: port, parser: protocol.NewParser()}, nil
}

func (c *Client) Close() error {
	return c.port.Close()
}

func (c *Client) Send(p protocol.Packet) error {
	var buf [protocol.MaxFrameLen]byte
	size := p.Encode(buf[:])
	if size == 0 {
		return errors.New("protocol encode failed")
	}
	n, err := c.port.Write(buf[:size])
	if err != nil {
		return err
	}
	if n != size {
		return errors.New("short write")
	}
	return nil
}

// feed 逐字节解析数据，把所有完整数据包追加到待取队列。
func (c *Client) feed(data []byte) {
	for _, b := range data {
		if p, ok := c.parser.Feed(b); ok {
			c.pending = append(c.pending, p)
		}
	}
}

// popPending 取走队列中的第一个数据包。
func (c *Client) popPending() protocol.Packet {
	p := c.pending[0]
	c.pending = c.pending[1:]
	return p
}

// ReadOne 读取并返回任意一个完整数据包。
func (c *Client) ReadOne(timeout time.Duration) (protocol.Packet, error) {
	if len(c.pending) > 0 {
		return c.popPending(), nil
	}
	deadline := time.Now().Add(timeout)
	buf := make([]byte, 64)
	for time.Now().Before(deadline) {
		n, err := c.port.Read(buf)
		if err != nil {
			return protocol.Packet{}, err
		}
		c.feed(buf[:n])
		if len(c.pending) > 0 {
			return c.popPending(), nil
		}
	}
	return protocol.Packet{}, ErrTimeout
}

// ReadResponse 读取直到收到匹配 seq 的响应帧。
func (c *Client) ReadResponse(seq uint8, timeout time.Duration) (protocol.Packet, error) {
	deadline := time.Now().Add(timeout)
	for time.Now().Before(deadline) {
		p, err := c.ReadOne(time.Until(deadline))
		if err != nil {
			return protocol.Packet{}, err
		}
		if p.Type == protocol.TypeRsp && p.Seq == seq {
			return p, nil
		}
	}
	return protocol.Packet{}, ErrTimeout
}
