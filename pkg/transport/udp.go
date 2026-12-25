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

const protoRxQueueCap = 64

// udpPort 实现基于 pkg/relay 的异步 UDP 中继通道：
//   - 独立 rxLoop 后台协程完成全部 UDP 接收、分片重组与按频道分发；
//   - ChanProtoRx 写入有界通道 protoRxCh 供 Read 消费，确保媒体帧重组与解码绝不阻塞控制面 RPC；
//   - ChanAgentRsp 按 req_id 唤醒等待中的 RequestAgentCmd，同时异步推送给 onStatus 回调；
//   - ChanMediaFrame 经独立 callbackLoop 交付 onMedia，与控制面完全解耦。
type udpPort struct {
	conn      *net.UDPConn
	reasm     *relay.Reassembler
	seq       atomic.Uint32
	reqSeq    atomic.Uint32
	writeMu   sync.Mutex
	splitBuf  [][]byte
	closed    atomic.Bool
	stopCh    chan struct{}
	wantVideo atomic.Bool

	protoRxCh chan []byte
	rxPending []byte

	rpcMu      sync.Mutex
	rpcWaiters map[uint32]chan relay.AgentRsp

	cbMu          sync.RWMutex
	onMedia       func(relay.MediaFrame)
	onStatus      func(relay.AgentRsp)
	cbPendingMu   sync.Mutex
	pendingMedia  *relay.MediaFrame
	pendingStatus *relay.AgentRsp
	cbNotify      chan struct{}

	wg sync.WaitGroup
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
		conn:       conn,
		reasm:      relay.NewReassembler(4, 250*time.Millisecond),
		stopCh:     make(chan struct{}),
		protoRxCh:  make(chan []byte, protoRxQueueCap),
		rpcWaiters: make(map[uint32]chan relay.AgentRsp),
		cbNotify:   make(chan struct{}, 1),
	}
	_ = u.sendSubscribe()
	u.wg.Add(3)
	go u.rxLoop()
	go u.keepaliveLoop()
	go u.callbackLoop()
	return u, nil
}

// rxLoop 是独立 UDP 接收与分片重组分发协程：媒体帧重组、JSON 解码与回调调度均在控制面 Read 之外执行。
func (u *udpPort) rxLoop() {
	defer u.wg.Done()
	buf := make([]byte, relay.MaxPacketBytes)
	for {
		if u.closed.Load() {
			return
		}
		_ = u.conn.SetReadDeadline(time.Now().Add(50 * time.Millisecond))
		n, err := u.conn.Read(buf)
		if err != nil {
			if u.closed.Load() {
				return
			}
			var ne net.Error
			if errors.As(err, &ne) && ne.Timeout() {
				continue
			}
			if errors.Is(err, syscall.ECONNREFUSED) {
				time.Sleep(5 * time.Millisecond)
				continue
			}
			return
		}
		pkt, err := relay.DecodeChunk(buf[:n])
		if err != nil {
			continue
		}
		payload, ok := u.reasm.Feed(pkt, time.Now())
		if !ok {
			continue
		}
		switch pkt.Channel {
		case relay.ChanProtoRx:
			// 非阻塞入队（满时丢最旧），确保媒体与控制面零互相阻塞。
			select {
			case u.protoRxCh <- payload:
			default:
				select {
				case <-u.protoRxCh:
				default:
				}
				select {
				case u.protoRxCh <- payload:
				default:
				}
			}
		case relay.ChanAgentRsp:
			var rsp relay.AgentRsp
			if json.Unmarshal(payload, &rsp) == nil {
				u.dispatchAgentRsp(rsp)
			}
		case relay.ChanMediaFrame:
			if mf, err := relay.DecodeMediaFrame(payload); err == nil {
				u.enqueueMedia(mf)
			}
		}
	}
}

func (u *udpPort) dispatchAgentRsp(rsp relay.AgentRsp) {
	if rsp.ReqID != 0 {
		u.rpcMu.Lock()
		ch, ok := u.rpcWaiters[rsp.ReqID]
		if ok {
			delete(u.rpcWaiters, rsp.ReqID)
		}
		u.rpcMu.Unlock()
		if ok {
			select {
			case ch <- rsp:
			default:
			}
		}
	}
	u.enqueueStatus(rsp)
}

func (u *udpPort) callbackLoop() {
	defer u.wg.Done()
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
	defer u.wg.Done()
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
	u.writeMu.Lock()
	defer u.writeMu.Unlock()
	if u.closed.Load() {
		return net.ErrClosed
	}
	chunks, err := relay.SplitInto(u.splitBuf, ch, fid, payload, relay.DefaultMTU)
	if err != nil {
		return err
	}
	u.splitBuf = chunks
	for _, c := range chunks {
		if _, err := u.conn.Write(c); err != nil {
			return err
		}
	}
	return nil
}

func (u *udpPort) Write(p []byte) (int, error) {
	if err := u.sendChannel(relay.ChanProtoTx, p); err != nil {
		return 0, err
	}
	return len(p), nil
}

func (u *udpPort) SendAgentCmd(cmd relay.AgentCmd) error {
	raw, err := json.Marshal(cmd)
	if err != nil {
		return err
	}
	return u.sendChannel(relay.ChanAgentCmd, raw)
}

func (u *udpPort) RequestAgentCmd(cmd relay.AgentCmd, timeout time.Duration) (relay.AgentRsp, error) {
	if timeout <= 0 {
		timeout = 500 * time.Millisecond
	}
	reqID := u.reqSeq.Add(1)
	if reqID == 0 {
		reqID = u.reqSeq.Add(1)
	}
	cmd.ReqID = reqID
	ch := make(chan relay.AgentRsp, 1)

	u.rpcMu.Lock()
	if u.closed.Load() {
		u.rpcMu.Unlock()
		return relay.AgentRsp{}, net.ErrClosed
	}
	u.rpcWaiters[reqID] = ch
	u.rpcMu.Unlock()

	defer func() {
		u.rpcMu.Lock()
		delete(u.rpcWaiters, reqID)
		u.rpcMu.Unlock()
	}()

	if err := u.SendAgentCmd(cmd); err != nil {
		return relay.AgentRsp{}, err
	}
	timer := time.NewTimer(timeout)
	defer timer.Stop()
	select {
	case rsp := <-ch:
		return rsp, nil
	case <-u.stopCh:
		return relay.AgentRsp{}, net.ErrClosed
	case <-timer.C:
		return relay.AgentRsp{}, ErrTimeout
	}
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
	if u.closed.Load() {
		return 0, net.ErrClosed
	}
	timer := time.NewTimer(READ_SLICE)
	defer timer.Stop()
	select {
	case payload := <-u.protoRxCh:
		copied := copy(p, payload)
		if copied < len(payload) {
			u.rxPending = append(u.rxPending[:0], payload[copied:]...)
		}
		return copied, nil
	case <-u.stopCh:
		return 0, net.ErrClosed
	case <-timer.C:
		return 0, nil
	}
}

func (u *udpPort) Close() error {
	if u.closed.Swap(true) {
		return nil
	}
	raw, _ := json.Marshal(relay.AgentCmd{Op: relay.OpUnsubscribe})
	u.writeMu.Lock()
	if chunks, err := relay.SplitInto(u.splitBuf, relay.ChanAgentCmd, u.seq.Add(1), raw, relay.DefaultMTU); err == nil {
		u.splitBuf = chunks
		for _, c := range chunks {
			_, _ = u.conn.Write(c)
		}
	}
	u.writeMu.Unlock()

	close(u.stopCh)
	err := u.conn.Close()
	u.wg.Wait()
	return err
}

func (c *Conn) IsUDP() bool {
	_, ok := c.port.(*udpPort)
	return ok
}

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

// RequestAgentCmd 发送带唯一 req_id 的 AgentCmd 并等待精确匹配的 AgentRsp（不被媒体流阻塞）。
func (c *Conn) RequestAgentCmd(cmd relay.AgentCmd, timeout time.Duration) (relay.AgentRsp, error) {
	u, ok := c.port.(*udpPort)
	if !ok {
		return relay.AgentRsp{}, errors.New("transport: RequestAgentCmd requires udp:// endpoint")
	}
	if cmd.Op == relay.OpSubscribe && cmd.WantVideo != nil {
		u.wantVideo.Store(*cmd.WantVideo)
	}
	return u.RequestAgentCmd(cmd, timeout)
}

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

func (c *Conn) SetAgentStatusHandler(fn func(relay.AgentRsp)) {
	if u, ok := c.port.(*udpPort); ok {
		u.cbMu.Lock()
		u.onStatus = fn
		u.cbMu.Unlock()
	}
}
