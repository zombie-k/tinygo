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
	port   serial.Port
	parser *protocol.Parser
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
	n := p.Encode(buf[:])
	if n == 0 {
		return errors.New("protocol encode failed")
	}
	_, err := c.port.Write(buf[:n])
	return err
}

// ReadOne 读取并返回任意一个完整数据包。
func (c *Client) ReadOne(timeout time.Duration) (protocol.Packet, error) {
	deadline := time.Now().Add(timeout)
	buf := make([]byte, 64)
	for time.Now().Before(deadline) {
		n, err := c.port.Read(buf)
		if err != nil {
			return protocol.Packet{}, err
		}
		for i := 0; i < n; i++ {
			if p, ok := c.parser.Feed(buf[i]); ok {
				return p, nil
			}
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
