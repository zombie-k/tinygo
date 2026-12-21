package transport

import (
	"encoding/json"
	"errors"
	"net"
	"sync"
	"sync/atomic"
	"syscall"
	"time"

	"github.com/zombie-k/tinygo/pkg/relay"
)

// portIO 抽象底层收发通道（串口 serial.Port 或 UDP relay 隧道均满足）。
type portIO interface {
	Read(p []byte) (int, error)
	Write(p []byte) (int, error)
	Close() error
}

// udpPort 实现基于 pkg/relay 的 UDP 中继客户端通道：
//   - Write 将编码后的 pkg/protocol 字节装入 ChanProtoTx 发往树莓派 car-agent；
//   - Read 接收 ChanProtoRx 原样吐给 Conn 的增量解码器，并顺带解析 ChanAgentRsp / ChanMediaFrame；
//   - 后台每 1 秒发送一次 subscribe 心跳，保证 car-agent 持续回传响应与遥测。
type udpPort struct {
	conn      *net.UDPConn
	reasm     *relay.Reassembler
	rxBuf     []byte
	rxPending []byte
	seq       atomic.Uint32
	writeMu   sync.Mutex
	closed    atomic.Bool
	stopCh    chan struct{}
	doneCh    chan struct{}
	wantVideo atomic.Bool

	cbMu          sync.RWMutex
	onMedia       func(relay.MediaFrame)
	onStatus      func(relay.AgentRsp)
	cbPendingMu   sync.Mutex
	pendingMedia  *relay.MediaFrame
	pendingStatus *relay.AgentRsp
	cbNotify      chan struct{}
	cbDone        chan struct{}
}

func openUDP(addr string) (*udpPort, error) {
	raddr, err := net.ResolveUDPAddr("udp", addr)
	if err != nil {
		return nil, err
	}
	conn, err := net.DialUDP("udp", nil, raddr)
	if err != nil {
		return nil, err
	}
	_ = conn.SetReadBuffer(2 << 20)
	u := &udpPort{
		conn:     conn,
		reasm:    relay.NewReassembler(4, 250*time.Millisecond),
		rxBuf:    make([]byte, relay.MaxPacketBytes),
		stopCh:   make(chan struct{}),
		doneCh:   make(chan struct{}),
		cbNotify: make(chan struct{}, 1),
		cbDone:   make(chan struct{}),
	}
	// 建链后立即发一次订阅（默认不拉视频流，ioctl/gamepad 零视频带宽开销）。
	_ = u.sendSubscribe()
	go u.keepaliveLoop()
	go u.callbackLoop()
	return u, nil
}

func (u *udpPort) callbackLoop() {
	defer close(u.cbDone)
	for {
		select {
		case <-u.stopCh:
			return
		case <-u.cbNotify:
		}
		for {
			u.cbPendingMu.Lock()
			mf := u.pendingMedia
			u.pendingMedia = nil
			st := u.pendingStatus
			u.pendingStatus = nil
			u.cbPendingMu.Unlock()
			if mf == nil && st == nil {
				break
			}
			if st != nil {
				u.cbMu.RLock()
				fn := u.onStatus
				u.cbMu.RUnlock()
				if fn != nil {
					fn(*st)
				}
			}
			if mf != nil {
				u.cbMu.RLock()
				fn := u.onMedia
				u.cbMu.RUnlock()
				if fn != nil {
					fn(*mf)
				}
			}
		}
	}
}

func (u *udpPort) enqueueStatus(rsp relay.AgentRsp) {
	u.cbPendingMu.Lock()
	u.pendingStatus = &rsp
	u.cbPendingMu.Unlock()
	select {
	case u.cbNotify <- struct{}{}:
	default:
	}
}

func (u *udpPort) enqueueMedia(mf relay.MediaFrame) {
	u.cbPendingMu.Lock()
	u.pendingMedia = &mf
	u.cbPendingMu.Unlock()
	select {
	case u.cbNotify <- struct{}{}:
	default:
	}
}

func (u *udpPort) keepaliveLoop() {
	defer close(u.doneCh)
	tk := time.NewTicker(1 * time.Second)
	defer tk.Stop()
	for {
		select {
		case <-u.stopCh:
			return
		case <-tk.C:
			_ = u.sendSubscribe()
		}
	}
}

func (u *udpPort) sendSubscribe() error {
	wv := u.wantVideo.Load()
	return u.SendAgentCmd(relay.AgentCmd{
		Op:        relay.OpSubscribe,
		WantVideo: &wv,
	})
}

func (u *udpPort) sendChannel(ch relay.Channel, payload []byte) error {
	fid := u.seq.Add(1)
	chunks, err := relay.Split(ch, fid, payload, relay.DefaultMTU)
	if err != nil {
		return err
	}
	u.writeMu.Lock()
	defer u.writeMu.Unlock()
	if u.closed.Load() {
		return net.ErrClosed
	}
	for _, c := range chunks {
		if _, err := u.conn.Write(c); err != nil {
			return err
		}
	}
	return nil
}

// Write 发送完整编码后的 pkg/protocol 帧字节（ChanProtoTx）。
func (u *udpPort) Write(p []byte) (int, error) {
	if err := u.sendChannel(relay.ChanProtoTx, p); err != nil {
		return 0, err
	}
	return len(p), nil
}

// SendAgentCmd 向树莓派 car-agent 发送控制面信令（ChanAgentCmd）。
func (u *udpPort) SendAgentCmd(cmd relay.AgentCmd) error {
	raw, err := json.Marshal(cmd)
	if err != nil {
		return err
	}
	return u.sendChannel(relay.ChanAgentCmd, raw)
}

func (u *udpPort) Read(p []byte) (int, error) {
	if len(u.rxPending) > 0 {
		copied := copy(p, u.rxPending)
		u.rxPending = u.rxPending[copied:]
		if len(u.rxPending) == 0 {
			u.rxPending = nil
		}
		return copied, nil
	}
	deadline := time.Now().Add(READ_SLICE)
	for {
		if u.closed.Load() {
			return 0, net.ErrClosed
		}
		_ = u.conn.SetReadDeadline(deadline)
		n, err := u.conn.Read(u.rxBuf)
		if err != nil {
			var ne net.Error
			if errors.As(err, &ne) && ne.Timeout() {
				return 0, nil
			}
			// 远端 car-agent 尚未启动或刚重启时，已连接 UDP 会收到瞬态 ICMP Port Unreachable，
			// 将其视作可恢复空读而非致命断开，等待保活订阅重连。
			if errors.Is(err, syscall.ECONNREFUSED) {
				if !time.Now().Before(deadline) {
					return 0, nil
				}
				time.Sleep(5 * time.Millisecond)
				continue
			}
			return 0, err
		}
		pkt, err := relay.DecodeChunk(u.rxBuf[:n])
		if err != nil {
			continue
		}
		payload, ok := u.reasm.Feed(pkt, time.Now())
		if !ok {
			continue
		}
		switch pkt.Channel {
		case relay.ChanProtoRx:
			copied := copy(p, payload)
			if copied < len(payload) {
				u.rxPending = append(u.rxPending[:0], payload[copied:]...)
			}
			return copied, nil
		case relay.ChanAgentRsp:
			var rsp relay.AgentRsp
			if json.Unmarshal(payload, &rsp) == nil {
				u.enqueueStatus(rsp)
			}
		case relay.ChanMediaFrame:
			if mf, err := relay.DecodeMediaFrame(payload); err == nil {
				u.enqueueMedia(mf)
			}
		}
		if !time.Now().Before(deadline) {
			return 0, nil
		}
	}
}

func (u *udpPort) Close() error {
	if u.closed.Swap(true) {
		return nil
	}
	close(u.stopCh)
	<-u.doneCh
	<-u.cbDone
	raw, _ := json.Marshal(relay.AgentCmd{Op: relay.OpUnsubscribe})
	chunks, splitErr := relay.Split(relay.ChanAgentCmd, u.seq.Add(1), raw, relay.DefaultMTU)
	u.writeMu.Lock()
	defer u.writeMu.Unlock()
	if splitErr == nil {
		for _, c := range chunks {
			_, _ = u.conn.Write(c)
		}
	}
	return u.conn.Close()
}

// IsUDP 返回当前连接是否经由 UDP car-agent 中继。
func (c *Conn) IsUDP() bool {
	_, ok := c.port.(*udpPort)
	return ok
}

// SendAgentCmd 仅在 UDP 模式下向树莓派 car-agent 发送控制面信令（如切控制权、在线调 Kp/Kd）。
func (c *Conn) SendAgentCmd(cmd relay.AgentCmd) error {
	u, ok := c.port.(*udpPort)
	if !ok {
		return errors.New("transport: SendAgentCmd requires udp:// endpoint")
	}
	if cmd.Op == relay.OpSubscribe && cmd.WantVideo != nil {
		u.wantVideo.Store(*cmd.WantVideo)
	}
	return u.SendAgentCmd(cmd)
}

// SetMediaHandler 注册 UDP 模式下收到 MEDIA_FRAME（Meta + JPEG）时的回调。
func (c *Conn) SetMediaHandler(fn func(relay.MediaFrame)) {
	if u, ok := c.port.(*udpPort); ok {
		u.cbMu.Lock()
		u.onMedia = fn
		u.cbMu.Unlock()
		want := fn != nil
		u.wantVideo.Store(want)
		_ = u.sendSubscribe()
	}
}

// SetAgentStatusHandler 注册 UDP 模式下收到 AGENT_RSP 时的回调。
func (c *Conn) SetAgentStatusHandler(fn func(relay.AgentRsp)) {
	if u, ok := c.port.(*udpPort); ok {
		u.cbMu.Lock()
		u.onStatus = fn
		u.cbMu.Unlock()
	}
}
