// Package transport 提供面向串口（serial://）与树莓派 UDP Relay v2（udp://）的统一 Go 传输抽象。
//
// 并发与通道不变量：
//   - 串口端点使用读写分离加锁保护序列号与帧收发；
//   - UDP 端点启动独立 rxLoop 协程完成 14B 分片重组并按通道分流，媒体帧解码绝不阻塞控制面 RPC；
//   - RequestAgentCmd 携带单调 req_id 精确匹配 AgentRsp，避免异步 UDP 应答错配。
package transport

import (
	"errors"
	"fmt"
	"io"
	"path/filepath"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"go.bug.st/serial"
)

var (
	ErrTimeout  = errors.New("no response from car (timeout)")
	ErrLinkDown = errors.New("bluetooth link is down")
)

const (
	RFCOMM_CONNECT = 8 * time.Second
	READ_SLICE     = 20 * time.Millisecond
	MAX_PENDING    = 32
)

// portIO 抽象底层字节收发通道（serial.Port 或 udpPort）。
type portIO interface {
	Read(p []byte) (int, error)
	Write(p []byte) (int, error)
	Close() error
}

// Conn 是到小车的统一传输连接；读侧（Request/Poll）面向单 goroutine，Send/SendAgentCmd 并发安全。
type Conn struct {
	port    portIO
	dec     protocol.Decoder
	seq     atomic.Uint32
	writeMu sync.Mutex
	timeout time.Duration
	buf     [64]byte
	pending []protocol.Frame
}

// Open 打开串口或 UDP 中继连接。
func Open(name string, baud int, timeout time.Duration) (*Conn, error) {
	ep, err := ParseEndpoint(name)
	if err != nil {
		return nil, err
	}
	if ep.Kind == EndpointUDP {
		u, err := openUDP(ep.Address)
		if err != nil {
			return nil, err
		}
		return &Conn{port: u, timeout: timeout}, nil
	}
	p, err := serial.Open(ep.Address, &serial.Mode{BaudRate: baud})
	if err != nil {
		return nil, err
	}
	if err := p.SetReadTimeout(READ_SLICE); err != nil {
		_ = p.Close()
		return nil, err
	}
	c := &Conn{port: p, timeout: timeout}
	if isRFComm(ep.Address) {
		if err := c.waitConnected(time.Now().Add(RFCOMM_CONNECT)); err != nil {
			_ = c.Close()
			return nil, fmt.Errorf("%w: %s", ErrLinkDown, ep.Address)
		}
	}
	return c, nil
}

func isRFComm(name string) bool {
	return strings.HasPrefix(filepath.Base(name), "rfcomm")
}

func (c *Conn) waitConnected(deadline time.Time) error {
	var lastProbe time.Time
	for {
		if lastProbe.IsZero() || time.Since(lastProbe) >= 500*time.Millisecond {
			_ = c.Send(protocol.PingFrame(c.NextSeq()))
			lastProbe = time.Now()
		}
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			if errors.Is(err, io.EOF) && time.Now().Before(deadline) {
				time.Sleep(20 * time.Millisecond)
				continue
			}
			return err
		}
		if n > 0 {
			for i := 0; i < n; i++ {
				if fr, ok := c.dec.Feed(c.buf[i]); ok {
					c.queueFrame(fr)
				}
			}
			return nil
		}
		if !time.Now().Before(deadline) {
			return ErrTimeout
		}
	}
}

func (c *Conn) Close() error { return c.port.Close() }

func (c *Conn) NextSeq() uint8 { return uint8(c.seq.Add(1)) }

func (c *Conn) Send(f protocol.Frame) error {
	var buf [protocol.MAX_FRAME]byte
	n := protocol.Encode(f, buf[:])
	if n == 0 {
		return errors.New("transport: frame encode failed (payload too large)")
	}
	c.writeMu.Lock()
	defer c.writeMu.Unlock()
	for off := 0; off < n; {
		m, err := c.port.Write(buf[off:n])
		if err != nil {
			return err
		}
		if m == 0 {
			return io.ErrUnexpectedEOF
		}
		off += m
	}
	return nil
}

func (c *Conn) Request(f protocol.Frame) (protocol.Frame, error) {
	for {
		if _, ok := c.takeMatching(f); !ok {
			break
		}
	}
	if err := c.Send(f); err != nil {
		return protocol.Frame{}, err
	}
	deadline := time.Now().Add(c.timeout)
	for {
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			return protocol.Frame{}, err
		}
		var matched protocol.Frame
		found := false
		for i := 0; i < n; i++ {
			fr, ok := c.dec.Feed(c.buf[i])
			if !ok {
				continue
			}
			if !found && fr.Type == protocol.TYPE_RSP && fr.Dev == f.Dev && fr.Cmd == f.Cmd && fr.Seq == f.Seq {
				matched = fr
				found = true
				continue
			}
			c.queueFrame(fr)
		}
		if found {
			return matched, nil
		}
		if !time.Now().Before(deadline) {
			return protocol.Frame{}, ErrTimeout
		}
	}
}

func (c *Conn) Poll(wait time.Duration) (protocol.Frame, bool, error) {
	if fr, ok := c.takePending(); ok {
		return fr, true, nil
	}
	deadline := time.Now().Add(wait)
	for {
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			return protocol.Frame{}, false, err
		}
		for i := 0; i < n; i++ {
			if fr, ok := c.dec.Feed(c.buf[i]); ok {
				c.queueFrame(fr)
			}
		}
		if fr, ok := c.takePending(); ok {
			return fr, true, nil
		}
		if !time.Now().Before(deadline) {
			return protocol.Frame{}, false, nil
		}
	}
}

func (c *Conn) DiscardPending() { c.pending = nil }

func (c *Conn) queueFrame(f protocol.Frame) {
	if len(c.pending) >= MAX_PENDING {
		copy(c.pending, c.pending[1:])
		c.pending = c.pending[:MAX_PENDING-1]
	}
	c.pending = append(c.pending, f)
}

func (c *Conn) takePending() (protocol.Frame, bool) {
	if len(c.pending) == 0 {
		return protocol.Frame{}, false
	}
	f := c.pending[0]
	copy(c.pending, c.pending[1:])
	c.pending = c.pending[:len(c.pending)-1]
	return f, true
}

func (c *Conn) takeMatching(req protocol.Frame) (protocol.Frame, bool) {
	for i, f := range c.pending {
		if f.Type == protocol.TYPE_RSP && f.Dev == req.Dev && f.Cmd == req.Cmd && f.Seq == req.Seq {
			copy(c.pending[i:], c.pending[i+1:])
			c.pending = c.pending[:len(c.pending)-1]
			return f, true
		}
	}
	return protocol.Frame{}, false
}
