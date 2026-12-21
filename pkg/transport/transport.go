// Package transport 是 edge/agent 与 host/{ioctl,gamepad} 共用的
// Go 统一传输层，透明屏蔽底层物理介质：
//   - serial://（/dev/ttyUSB0、/dev/rfcomm0 等本地串口，自动处理蓝牙 RFCOMM 建链等待）；
//   - udp://（经树莓派 edge/agent + pkg/relay 的单端口双工中继隧道）。
//
// 本包只负责字节/帧的收发、请求/响应匹配（TYPE_RSP + Dev + Cmd + Seq）与待取帧缓冲，
// 不包含业务命令帧构造（在 pkg/protocol）或 CLI 文本解析（在 host/ioctl）。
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

// ErrTimeout 表示小车在截止时间前没有回出与请求匹配的响应帧。
var ErrTimeout = errors.New("no response from car (timeout)")

// ErrLinkDown 表示串口节点能打开，但蓝牙 SPP 在限定时间内没有送来任何字节。
// /dev/rfcommN 的 open 会立刻返回，真正的连接还要几秒；这段时间里发的命令
// 被内核先攒着，500ms 的协议超时等不到应答。
var ErrLinkDown = errors.New("bluetooth link is down")

// RFCOMM_CONNECT 是等待 /dev/rfcommN 出现第一批字节的上限。实测这条 HC-05
// 链路从 open 到第一帧大约 5 秒。
const RFCOMM_CONNECT = 8 * time.Second

// READ_SLICE 是单次串口 Read 的阻塞上限；Request/Poll 每轮读后都会重新检查
// 截止时间，短片读让超时判断与 Ctrl-C 都能及时响应。
const READ_SLICE = 20 * time.Millisecond

// MAX_PENDING 是待取帧队列上限。一次串口读取可能解出多帧（遥测、其他请求
// 的响应），读侧只消费其中一帧时其余帧暂存于此；队列满时丢弃最旧的帧，
// 保证长时间只读遥测也不会让内存无限增长。
const MAX_PENDING = 32

// Conn 是一条到小车的统一传输连接（支持直连串口 serial:// 与经树莓派中继 udp://）：
// 持有增量解码器、一个 8 位请求序号和待取帧队列。读侧（Request 或 Poll）应由单个
// goroutine 使用；Send 可与读并行。
type Conn struct {
	port    portIO
	dec     protocol.Decoder
	seq     atomic.Uint32
	writeMu sync.Mutex
	timeout time.Duration
	buf     [64]byte
	pending []protocol.Frame
}

// Open 打开统一连接端点：
//   - "/dev/ttyUSB0" / "serial:///dev/ttyUSB0" / "/dev/rfcomm0" -> 直连串口；
//   - "udp://<pi-ip>:9000" -> 经树莓派 edge/agent 的 UDP 中继隧道（与串口完全同接口）。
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
		p.Close()
		return nil, err
	}
	c := &Conn{port: p, timeout: timeout}
	if isRFComm(ep.Address) {
		if err := c.waitConnected(time.Now().Add(RFCOMM_CONNECT)); err != nil {
			c.Close()
			return nil, fmt.Errorf("%w: %s", ErrLinkDown, ep.Address)
		}
	}
	return c, nil
}

// isRFComm 只认设备名以 rfcomm 开头的节点。USB 串口打开后就是通的，不能套这几秒等待。
func isRFComm(name string) bool {
	return strings.HasPrefix(filepath.Base(name), "rfcomm")
}

// waitConnected 读到任意字节即认为蓝牙已经连上，并把其中解出的帧入队；
// 每 500ms 主动发一次 Ping 探针，确保固件关闭遥测（TelemetryEnabled=false）时也能建链。
// 截止时间前一直是空读则返回 ErrTimeout，由 Open 换成 ErrLinkDown。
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

// Close 关闭底层串口或 UDP 套接字。
func (c *Conn) Close() error { return c.port.Close() }

// NextSeq 返回下一个 8 位请求序号：从 1 开始，255 后回绕到 0 继续（并发安全）。
func (c *Conn) NextSeq() uint8 {
	return uint8(c.seq.Add(1))
}

// Send 写出一个已构造好的帧，属 fire-and-forget：不等待响应。编码失败
// （载荷超过 32 字节）或写入不足会返回错误；内部持写锁保证与并发 Request/Send 串行写出。
func (c *Conn) Send(f protocol.Frame) error {
	var buf [protocol.MAX_FRAME]byte
	n := protocol.Encode(f, buf[:])
	if n == 0 {
		return errors.New("transport: frame encode failed (payload too large)")
	}
	c.writeMu.Lock()
	defer c.writeMu.Unlock()
	// 串口写可能短写，循环直到整帧发送完毕。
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

// Request 发送 f，并等待 Dev、Cmd、Seq 全部回显匹配的 TYPE_RSP 帧。
// 发送前先清掉待取队列中同 (Dev,Cmd,Seq) 的陈旧残留应答，确保本次一定真实发送 f；
// 每次 Read 解出的全部字节都会完整喂给 Decoder，匹配帧保存并在整块处理完后返回，
// 其余同块粘包帧（遥测/后续响应）全部入队，不会因提前 return 丢失尾部字节。
func (c *Conn) Request(f protocol.Frame) (protocol.Frame, error) {
	// 丢弃此前超时遗留的同标识旧响应，防止不发新帧直接返回陈旧 RSP。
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

// Poll 在 wait 窗口内等待任意一帧；待取队列非空时立即返回队首帧，不读底层端口。
// 否则读一次端口，把解出的全部帧入队并返回第一帧，其余帧留给后续调用。
// 窗口到期仍无帧时返回 ok=false。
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

// queueFrame 把解码出的帧追加到待取队列尾部；队列已满时丢弃最旧一帧
// （drop-oldest），保持内存有界。读侧单 goroutine 使用，无需加锁。
func (c *Conn) queueFrame(f protocol.Frame) {
	if len(c.pending) >= MAX_PENDING {
		copy(c.pending, c.pending[1:])
		c.pending = c.pending[:MAX_PENDING-1]
	}
	c.pending = append(c.pending, f)
}

// DiscardPending 丢掉已经入队、还没被 Poll/Request 取走的帧。
// 蓝牙等待和启动三帧期间攒下的遥测是武装前的状态，不能再拿来判断链路。
func (c *Conn) DiscardPending() {
	c.pending = nil
}

// takePending 按先进先出弹出队首帧；队列为空时 ok=false。
func (c *Conn) takePending() (protocol.Frame, bool) {
	if len(c.pending) == 0 {
		return protocol.Frame{}, false
	}
	f := c.pending[0]
	copy(c.pending, c.pending[1:])
	c.pending = c.pending[:len(c.pending)-1]
	return f, true
}

// takeMatching 在待取队列中查找 TYPE_RSP + Dev + Cmd + Seq 四项全部匹配的
// 响应并移除；未匹配的帧保持原有相对顺序留在队列中。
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
