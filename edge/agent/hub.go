package main

import (
	"context"
	"encoding/json"
	"fmt"
	"net"
	"sync"
	"sync/atomic"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/follow"
)

// stm32Port 是 Hub 访问 STM32 串口的最小接口（实车用 *transport.Conn，单测可注入假串口）。
type stm32Port interface {
	Send(f protocol.Frame) error
	Poll(wait time.Duration) (protocol.Frame, bool, error)
	NextSeq() uint8
	Close() error
}

// visionHooks 是可选视觉插件向 Hub 暴露的在线调参/复位钩子（非视觉模式下为 nil）。
type visionHooks interface {
	Status() (trackMode string, yawKp, yawKd, pitchKp, pitchKd float64)
	ApplyTuning(cmd relay.AgentCmd) error
	ResetTracker()
}

// subscriber 记录单个通过 UDP 接入的 PC 地面站对端及其视频订阅偏好。
type subscriber struct {
	addr        *net.UDPAddr // PC 地面站 UDP 源地址（用于下行回推协议帧、Agent 状态与媒体流）
	wantVideo   bool         // 是否订阅同步 JPEG+Meta 视觉流；全部订阅者为 false 时车端零 JPEG 编码开销
	jpegQuality int          // 期望 JPEG 压缩质量（1..100，当前作为客户端请求元数据保留）
	lastSeen    time.Time    // 最近一次收到该对端任意合法 UDP 包的时间，超 subscriberTTL 自动清理
}

const (
	subscriberTTL        = 3500 * time.Millisecond // UDP 订阅者失活剔除超时（对端 1s 保活，容忍 3 次丢包）
	telemetryStaleTTL    = 1500 * time.Millisecond // STM32 遥测保鲜期；超时视作链路未知并拒绝视觉继续驱动（fail-closed）
	visionCmdStaleTTL    = 300 * time.Millisecond  // 视觉最新控制指令有效期；推理卡顿超此时长自动归零停稳
	visionStartupGrace   = 600 * time.Millisecond  // 切入 OwnerVision 后的起步宽限期，允许首帧推理尚未产出
	maxUDPPeers          = 32                      // 允许同时登记的最大 UDP 订阅对端数，防匿名包耗尽内存
	maxSerialConsecError = 10                      // 串口连续 Poll 错误上限；达到后退出进程交由 systemd/上层重启
)

// stampedVisionCmd 封装视觉线程产出的最新一拍控制指令及其生成时刻（用于 300ms 陈旧度判定）。
type stampedVisionCmd struct {
	cmd follow.Command // 视觉控制律输出的油门、转向与二维云台目标角
	at  time.Time      // 指令生成时间戳（零值表示尚未产出有效视觉指令）
}

// Hub 是运行在树莓派上的唯一车端中枢，同时支持：
//   - 模式 C（树莓派直连 STM32 独立运行）：listenAddr="" 或无 PC 订阅时零 JPEG 编码、零 UDP 发包；
//   - 模式 B（PC 经 UDP 接入树莓派）：双向透传 pkg/protocol、仲裁控制权（pc / vision）、异步广播 Meta+JPEG。
type Hub struct {
	car    stm32Port   // STM32 串口传输接口（由 carMu 串行化写入）
	carMu  sync.Mutex  // 保护 car.Send 写入串行化，防止多协程交错破坏串口帧边界
	vision visionHooks // 可选视觉插件在线调参/复位钩子（纯透传模式下为 nil）

	udpConn *net.UDPConn           // UDP 监听套接字（模式 C 无网络监听时为 nil）
	udpMu   sync.Mutex             // 保护 udpConn.WriteToUDP 写入串行化（媒体分片发送每 8 片锁外让步）
	udpSeq  atomic.Uint32          // UDP 分片外层 FrameID 单调递增计数器
	subMu   sync.RWMutex           // 保护 subs 订阅者表
	subs    map[string]*subscriber // 活跃 UDP 对端表（key 为 addr.String()，上限 maxUDPPeers）

	ownerMu         sync.RWMutex // 保护 owner / ownerGen / visionLinkReady 控制权状态
	owner           relay.Owner  // 当前 STM32 运动控制权归属（OwnerPC 或 OwnerVision）
	ownerGen        uint64       // 控制权切换代次，防止视觉发包协程在切权竞态中把旧控制帧误写到串口
	visionLinkReady bool         // 视觉主导下是否已完成对 STM32 的 Offboard + Arm 握手

	stm32Mu     sync.RWMutex       // 保护最近一帧 STM32 遥测快照
	stm32Tel    protocol.Telemetry // 最近一次从 STM32 解码的 24B 遥测数据
	stm32TelAt  time.Time          // 最近一次收到 STM32 遥测的本地时刻（供 telemetryStaleTTL 判定）
	hasSTM32Tel bool               // 启动后是否收到过至少一帧 STM32 遥测

	visionCmdSlot capture.Slot[stampedVisionCmd] // 无锁最新帧槽：视觉推理线程写，100ms 驱动循环读
	mediaSlot     capture.Slot[relay.MediaFrame] // 无锁最新帧槽：视觉线程写最新 JPEG+Meta，UDP 媒体发送协程读
	mediaNotify   chan struct{}                  // 容量 1 的非阻塞信号量，唤醒 UDP 媒体广播协程
}

// NewHub 创建车端中枢。hasVision 为真时默认由树莓派视觉闭环主导（OwnerVision），否则为 PC 中继（OwnerPC）。
func NewHub(car stm32Port, listenAddr string, vision visionHooks) (*Hub, error) {
	owner := relay.OwnerPC
	if vision != nil {
		owner = relay.OwnerVision
	}
	h := &Hub{
		car:         car,
		vision:      vision,
		subs:        make(map[string]*subscriber),
		owner:       owner,
		mediaNotify: make(chan struct{}, 1),
	}
	if listenAddr != "" {
		uaddr, err := net.ResolveUDPAddr("udp", listenAddr)
		if err != nil {
			return nil, fmt.Errorf("agent: resolve listen %s: %w", listenAddr, err)
		}
		conn, err := net.ListenUDP("udp", uaddr)
		if err != nil {
			return nil, fmt.Errorf("agent: listen udp %s: %w", listenAddr, err)
		}
		_ = conn.SetWriteBuffer(2 << 20)
		h.udpConn = conn
	}
	return h, nil
}

// LocalUDPAddr 返回实际绑定的 UDP 地址（测试用 ":0" 时很有用；模式 C 无 UDP 时返回 ""）。
func (h *Hub) LocalUDPAddr() string {
	if h.udpConn == nil {
		return ""
	}
	return h.udpConn.LocalAddr().String()
}

// Owner 返回当前持有 STM32 运动控制权的角色。
func (h *Hub) Owner() relay.Owner {
	h.ownerMu.RLock()
	defer h.ownerMu.RUnlock()
	return h.owner
}

// SetOwner 切换控制权。从 OwnerVision 切到 OwnerPC 时先发安全零油门，避免视觉残余油门保持。
func (h *Hub) SetOwner(next relay.Owner) error {
	if next != relay.OwnerPC && next != relay.OwnerVision {
		return fmt.Errorf("unsupported owner %q (want pc or vision)", next)
	}
	if next == relay.OwnerVision && h.vision == nil {
		return fmt.Errorf("vision plugin is not enabled on this agent")
	}
	h.ownerMu.Lock()
	prev := h.owner
	h.owner = next
	if next != prev {
		h.ownerGen++
	}
	if next == relay.OwnerVision && prev != relay.OwnerVision {
		h.visionLinkReady = false
	}
	h.ownerMu.Unlock()

	if next == relay.OwnerVision && prev != relay.OwnerVision {
		h.visionCmdSlot.Store(stampedVisionCmd{})
		if h.vision != nil {
			h.vision.ResetTracker()
		}
	}
	if prev == relay.OwnerVision && next == relay.OwnerPC {
		_ = h.sendCarFrame(protocol.DriveFrame(h.nextCarSeq(), 0, 0))
	}
	if next != prev {
		h.broadcastAgentRsp()
	}
	return nil
}

// HasVideoSubscribers 供视觉采集线程按需决定是否编码 JPEG：无 PC 观看时返回 false，零额外 CPU 开销。
func (h *Hub) HasVideoSubscribers() (bool, int) {
	if h.udpConn == nil {
		return false, 0
	}
	now := time.Now()
	h.subMu.RLock()
	defer h.subMu.RUnlock()
	bestQ := 0
	for _, s := range h.subs {
		if now.Sub(s.lastSeen) <= subscriberTTL && s.wantVideo {
			q := s.jpegQuality
			if q <= 0 {
				q = 70
			}
			if q > bestQ {
				bestQ = q
			}
		}
	}
	return bestQ > 0, bestQ
}

// TelemetrySnapshot 返回最近一次收到的新鲜 STM32 遥测值拷贝；尚未收到或已超时失效时返回 nil。
func (h *Hub) TelemetrySnapshot() *protocol.Telemetry {
	h.stm32Mu.RLock()
	defer h.stm32Mu.RUnlock()
	if !h.hasSTM32Tel || time.Since(h.stm32TelAt) > telemetryStaleTTL {
		return nil
	}
	cp := h.stm32Tel
	return &cp
}

// SubmitVisionCommand 由本地视觉跟踪线程每帧调用，覆写带时间戳的最新视觉目标指令。
func (h *Hub) SubmitVisionCommand(cmd follow.Command) {
	h.visionCmdSlot.Store(stampedVisionCmd{cmd: cmd, at: time.Now()})
}

// PublishMedia 异步推送最新同步媒体帧（Meta + 可选 JPEG），永不阻塞调用方。
func (h *Hub) PublishMedia(mf relay.MediaFrame) {
	if h.udpConn == nil {
		return
	}
	h.mediaSlot.Store(mf)
	select {
	case h.mediaNotify <- struct{}{}:
	default:
	}
}

// Run 启动中枢全部后台协程（串口读回传、视觉控制调度、UDP 收包与媒体广播），
// 直到 ctx 取消或串口出现持续不可恢复错误（防 USB 串口热拔出后永久僵尸空转）。
func (h *Hub) Run(ctx context.Context) error {
	runCtx, cancelRun := context.WithCancel(ctx)
	defer cancelRun()

	var fatalErrMu sync.Mutex
	var fatalErr error
	setFatal := func(err error) {
		if err == nil {
			return
		}
		fatalErrMu.Lock()
		if fatalErr == nil {
			fatalErr = err
		}
		fatalErrMu.Unlock()
		cancelRun()
	}

	var wg sync.WaitGroup
	wg.Add(1)
	go func() {
		defer wg.Done()
		if err := h.serialRxLoop(runCtx); err != nil {
			setFatal(err)
		}
	}()

	if h.vision != nil {
		wg.Add(1)
		go func() {
			defer wg.Done()
			h.visionDriveLoop(runCtx)
		}()
	}

	if h.udpConn != nil {
		wg.Add(2)
		go func() {
			defer wg.Done()
			h.udpRxLoop(runCtx)
		}()
		go func() {
			defer wg.Done()
			h.mediaTxLoop(runCtx)
		}()
	}

	<-runCtx.Done()
	if h.udpConn != nil {
		_ = h.udpConn.Close()
	}
	wg.Wait()
	// 退出前确保安全停车：帧间留 15ms 间隔，避免 Stop 与 Mode(RC) 落入 STM32 同一 10ms 批处理被拒（RESULT_BUSY）。
	if h.car != nil && fatalErr == nil {
		frames := protocol.OffboardStopFrames(h.nextCarSeq)
		for i, f := range frames {
			_ = h.sendCarFrame(f)
			if i+1 < len(frames) {
				time.Sleep(15 * time.Millisecond)
			}
		}
	}
	return fatalErr
}

func (h *Hub) nextCarSeq() uint8 {
	h.carMu.Lock()
	defer h.carMu.Unlock()
	if h.car == nil {
		return 0
	}
	return h.car.NextSeq()
}

func (h *Hub) sendCarFrame(f protocol.Frame) error {
	h.carMu.Lock()
	defer h.carMu.Unlock()
	if h.car == nil {
		return nil
	}
	return h.car.Send(f)
}

// sendVisionCarFrame 在串口写锁内二次校验控制权与代次，根除“检查通过后发生 PC 急停/切权、
// 迟到的视觉启动帧或驱动帧反而在 STOP 之后下发给 STM32”的竞态窗口。
// 锁序约定：全文件仅此处嵌套锁（carMu -> ownerMu.RLock），所有写 ownerMu 的路径均先释放 ownerMu 再拿 carMu。
func (h *Hub) sendVisionCarFrame(gen uint64, f protocol.Frame) bool {
	h.carMu.Lock()
	defer h.carMu.Unlock()
	h.ownerMu.RLock()
	ok := h.owner == relay.OwnerVision && h.ownerGen == gen
	h.ownerMu.RUnlock()
	if !ok {
		return false
	}
	if h.car == nil {
		return true
	}
	_ = h.car.Send(f)
	return true
}

func (h *Hub) serialRxLoop(ctx context.Context) error {
	var encBuf [protocol.MAX_FRAME]byte
	consecErr := 0
	for ctx.Err() == nil {
		if h.car == nil {
			time.Sleep(50 * time.Millisecond)
			continue
		}
		fr, ok, err := h.car.Poll(20 * time.Millisecond)
		if err != nil {
			consecErr++
			if consecErr >= maxSerialConsecError {
				h.ownerMu.RLock()
				gen := h.ownerGen
				h.ownerMu.RUnlock()
				h.dropVisionToPC(gen)
				return fmt.Errorf("agent: stm32 serial failed %d consecutive times: %w", consecErr, err)
			}
			select {
			case <-ctx.Done():
				return nil
			case <-time.After(20 * time.Millisecond):
			}
			continue
		}
		consecErr = 0
		if !ok {
			continue
		}
		if tel, ok := protocol.DecodeTelemetry(fr); ok {
			h.stm32Mu.Lock()
			h.stm32Tel = tel
			h.stm32TelAt = time.Now()
			h.hasSTM32Tel = true
			h.stm32Mu.Unlock()
		}
		if h.udpConn != nil {
			n := protocol.Encode(fr, encBuf[:])
			if n > 0 {
				h.broadcastToSubscribers(relay.ChanProtoRx, encBuf[:n], false)
			}
		}
	}
	return nil
}

func (h *Hub) visionDriveLoop(ctx context.Context) {
	ticker := time.NewTicker(10 * time.Millisecond)
	defer ticker.Stop()

	var prev follow.Command
	var lastDrive, lastGimbal, lastPing time.Time
	var startupAt time.Time

	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
		h.ownerMu.Lock()
		if h.owner != relay.OwnerVision {
			h.ownerMu.Unlock()
			continue
		}
		gen := h.ownerGen
		ready := h.visionLinkReady
		if !ready {
			h.visionLinkReady = true
		}
		h.ownerMu.Unlock()

		if !ready {
			aborted := false
			for _, f := range protocol.OffboardStartupFrames(h.nextCarSeq) {
				if !h.sendVisionCarFrame(gen, f) {
					aborted = true
					break
				}
				select {
				case <-ctx.Done():
					return
				case <-time.After(15 * time.Millisecond):
				}
			}
			// 顺带开启遥测，确保 STM32 10Hz 状态回传
			if !aborted && !h.sendVisionCarFrame(gen, protocol.TelemetryEnableFrame(h.nextCarSeq(), true)) {
				aborted = true
			}
			if aborted {
				h.ownerMu.Lock()
				if h.ownerGen == gen {
					h.visionLinkReady = false
				}
				h.ownerMu.Unlock()
				continue
			}
			lastDrive, lastGimbal, lastPing = time.Time{}, time.Time{}, time.Time{}
			prev = follow.Command{}
			startupAt = time.Now()
		}

		now := time.Now()
		// 遥测健康看护：启动宽限期之后，一旦检测到 STM32 遥测失联或退出 Offboard/解除武装/触发故障
		// （如操作员按 PS2 SELECT 急停），立即交还控制权给 PC 并停止继续发云台/底盘指令。
		if !startupAt.IsZero() && now.Sub(startupAt) >= visionStartupGrace {
			h.stm32Mu.RLock()
			hasTel := h.hasSTM32Tel
			tel := h.stm32Tel
			telAt := h.stm32TelAt
			h.stm32Mu.RUnlock()
			// 严格 Fail-Closed：宽限期后若从未收到遥测、遥测超时或 STM32 离开 Offboard+Armed，均交还控制权给 PC。
			if !hasTel || now.Sub(telAt) > telemetryStaleTTL || !tel.OffboardHealthy() {
				h.dropVisionToPC(gen)
				continue
			}
		}

		stamped, ok := h.visionCmdSlot.Load()
		cmd := stamped.cmd
		if !ok || stamped.at.IsZero() || now.Sub(stamped.at) > visionCmdStaleTTL {
			// 推理卡顿/无新帧超过 300ms 时强制归零底盘运动，绝不用陈旧非零速度持续喂 STM32 500ms 链路看门狗。
			cmd.Throttle = 0
			cmd.Turn = 0
		}
		sinceDrive := now.Sub(lastDrive)
		if lastDrive.IsZero() {
			sinceDrive = follow.DrivePeriod
		}
		if follow.ShouldSendDrive(prev, cmd, sinceDrive) {
			if !h.sendVisionCarFrame(gen, protocol.DriveFrame(h.nextCarSeq(), cmd.Throttle, cmd.Turn)) {
				continue
			}
			lastDrive = now
		}

		sinceGimbal := now.Sub(lastGimbal)
		if lastGimbal.IsZero() {
			sinceGimbal = follow.DrivePeriod
		}
		if follow.ShouldSendGimbal(prev, cmd, sinceGimbal) {
			var f protocol.Frame
			if cmd.YawSet {
				pitch := cmd.Pitch
				if !cmd.PitchSet {
					pitch = 90
				}
				f = protocol.GimbalFrame(h.nextCarSeq(), pitch, cmd.Yaw)
			} else {
				f = protocol.PitchFrame(h.nextCarSeq(), cmd.Pitch)
			}
			if !h.sendVisionCarFrame(gen, f) {
				continue
			}
			lastGimbal = now
		}
		prev = cmd

		if lastPing.IsZero() || follow.ShouldSendPing(now.Sub(lastPing)) {
			if !h.sendVisionCarFrame(gen, protocol.PingFrame(h.nextCarSeq())) {
				continue
			}
			lastPing = now
		}
	}
}

func (h *Hub) dropVisionToPC(gen uint64) {
	h.ownerMu.Lock()
	changed := h.owner == relay.OwnerVision && h.ownerGen == gen
	if changed {
		h.owner = relay.OwnerPC
		h.ownerGen++
		h.visionLinkReady = false
	}
	h.ownerMu.Unlock()
	if changed {
		_ = h.sendCarFrame(protocol.DriveFrame(h.nextCarSeq(), 0, 0))
		h.broadcastAgentRsp()
	}
}

type peerReassembler struct {
	r        *relay.Reassembler
	lastSeen time.Time
}

func (h *Hub) udpRxLoop(ctx context.Context) {
	buf := make([]byte, relay.MaxPacketBytes)
	// 按发送端地址隔离分片重组器，避免多 PC 客户端共享同一 FrameID 空间导致串包或互相覆盖槽位。
	peers := make(map[string]*peerReassembler)
	var lastPrune time.Time

	for ctx.Err() == nil {
		_ = h.udpConn.SetReadDeadline(time.Now().Add(100 * time.Millisecond))
		n, raddr, err := h.udpConn.ReadFromUDP(buf)
		if err != nil {
			if ne, ok := err.(net.Error); ok && ne.Timeout() {
				continue
			}
			return
		}
		pkt, err := relay.DecodeChunk(buf[:n])
		if err != nil {
			continue
		}
		now := time.Now()
		if now.Sub(lastPrune) > subscriberTTL {
			for k, p := range peers {
				if now.Sub(p.lastSeen) > subscriberTTL {
					delete(peers, k)
				}
			}
			lastPrune = now
		}
		var payload []byte
		if pkt.TotalChunks == 1 {
			payload = make([]byte, len(pkt.Payload))
			copy(payload, pkt.Payload)
		} else {
			key := raddr.String()
			pr, ok := peers[key]
			if !ok {
				if len(peers) >= maxUDPPeers {
					continue
				}
				pr = &peerReassembler{r: relay.NewReassembler(4, 250*time.Millisecond)}
				peers[key] = pr
			}
			pr.lastSeen = now
			var done bool
			payload, done = pr.r.Feed(pkt, now)
			if !done {
				continue
			}
		}
		switch pkt.Channel {
		case relay.ChanProtoTx:
			h.touchSubscriber(raddr)
			h.handleProtoTx(payload, raddr)
		case relay.ChanAgentCmd:
			h.handleAgentCmd(payload, raddr)
		}
	}
}

func (h *Hub) handleProtoTx(raw []byte, raddr *net.UDPAddr) {
	var dec protocol.Decoder
	for _, b := range raw {
		fr, ok := dec.Feed(b)
		if !ok {
			continue
		}
		// 1. 急停最高优先级（TYPE_REQ 的 System.Stop 或 Chassis.Stop）：无论当前谁持有控制权，立即切回 PC 并向 STM32 急停。
		if fr.Type == protocol.TYPE_REQ &&
			((fr.Dev == protocol.DEV_SYSTEM && fr.Cmd == protocol.CMD_SYSTEM_STOP) ||
				(fr.Dev == protocol.DEV_CHASSIS && fr.Cmd == protocol.CMD_CHASSIS_STOP)) {
			h.ownerMu.Lock()
			prevOwner := h.owner
			h.owner = relay.OwnerPC
			h.ownerGen++
			h.visionLinkReady = false
			h.ownerMu.Unlock()
			_ = h.sendCarFrame(fr)
			if prevOwner != relay.OwnerPC {
				h.broadcastAgentRsp()
			}
			continue
		}

		// 2. 控制权仲裁（白名单）：视觉闭环主导时，仅放行明确只读请求，拒绝一切运动/舵机/调参写命令并回 RESULT_BUSY。
		if h.Owner() == relay.OwnerVision && !isReadOnlyFrame(fr) {
			h.replyProtoBusy(fr, raddr)
			continue
		}

		// 3. 转发给 STM32
		_ = h.sendCarFrame(fr)
	}
}

func isReadOnlyFrame(f protocol.Frame) bool {
	if f.Type != protocol.TYPE_REQ {
		return false
	}
	switch f.Dev {
	case protocol.DEV_SYSTEM:
		return f.Cmd == protocol.CMD_SYSTEM_PING || f.Cmd == protocol.CMD_SYSTEM_STATUS
	case protocol.DEV_SONAR:
		return f.Cmd == protocol.CMD_SONAR_READ
	case protocol.DEV_LINE:
		return f.Cmd == protocol.CMD_LINE_READ
	case protocol.DEV_IMU:
		return f.Cmd == protocol.CMD_IMU_READ_YAW
	default:
		return false
	}
}

func (h *Hub) replyProtoBusy(req protocol.Frame, raddr *net.UDPAddr) {
	var buf [protocol.MAX_FRAME]byte
	rsp := protocol.Frame{
		Type:    protocol.TYPE_RSP,
		Dev:     req.Dev,
		Cmd:     req.Cmd,
		Seq:     req.Seq,
		Len:     1,
		Payload: [protocol.MAX_PAYLOAD]byte{protocol.RESULT_BUSY},
	}
	n := protocol.Encode(rsp, buf[:])
	if n > 0 {
		h.sendTo(raddr, relay.ChanProtoRx, buf[:n])
	}
}

func (h *Hub) handleAgentCmd(raw []byte, raddr *net.UDPAddr) {
	var cmd relay.AgentCmd
	if err := json.Unmarshal(raw, &cmd); err != nil {
		h.sendAgentRsp(raddr, relay.AgentRsp{OK: false, Error: err.Error(), Owner: h.Owner(), HasVision: h.vision != nil})
		return
	}
	switch cmd.Op {
	case relay.OpSubscribe:
		h.subMu.Lock()
		key := raddr.String()
		s, ok := h.subs[key]
		if !ok {
			if len(h.subs) >= maxUDPPeers {
				h.pruneSubsLocked(time.Now())
			}
			if len(h.subs) < maxUDPPeers {
				s = &subscriber{addr: raddr, jpegQuality: 70}
				h.subs[key] = s
			}
		}
		if s != nil {
			s.lastSeen = time.Now()
			if cmd.WantVideo != nil {
				s.wantVideo = *cmd.WantVideo
			}
			if cmd.JPEGQuality >= 20 && cmd.JPEGQuality <= 95 {
				s.jpegQuality = cmd.JPEGQuality
			}
		}
		h.subMu.Unlock()
		h.sendAgentRsp(raddr, h.buildAgentRsp(true, ""))

	case relay.OpUnsubscribe:
		h.subMu.Lock()
		delete(h.subs, raddr.String())
		h.subMu.Unlock()

	case relay.OpSetOwner:
		h.touchSubscriber(raddr)
		if err := h.SetOwner(cmd.Owner); err != nil {
			h.sendAgentRsp(raddr, h.buildAgentRsp(false, err.Error()))
			return
		}
		h.sendAgentRsp(raddr, h.buildAgentRsp(true, ""))

	case relay.OpSetVision:
		h.touchSubscriber(raddr)
		if h.vision == nil {
			h.sendAgentRsp(raddr, h.buildAgentRsp(false, "vision plugin not enabled"))
			return
		}
		if err := h.vision.ApplyTuning(cmd); err != nil {
			h.sendAgentRsp(raddr, h.buildAgentRsp(false, err.Error()))
			return
		}
		h.sendAgentRsp(raddr, h.buildAgentRsp(true, ""))

	case relay.OpResetTracker:
		h.touchSubscriber(raddr)
		if h.vision != nil {
			h.vision.ResetTracker()
		}
		h.sendAgentRsp(raddr, h.buildAgentRsp(true, ""))

	case relay.OpGetState:
		h.touchSubscriber(raddr)
		h.sendAgentRsp(raddr, h.buildAgentRsp(true, ""))

	default:
		h.sendAgentRsp(raddr, h.buildAgentRsp(false, "unknown op: "+cmd.Op))
	}
}

func (h *Hub) buildAgentRsp(ok bool, errMsg string) relay.AgentRsp {
	rsp := relay.AgentRsp{
		OK:        ok,
		Error:     errMsg,
		Owner:     h.Owner(),
		HasVision: h.vision != nil,
	}
	if h.vision != nil {
		rsp.TrackMode, rsp.YawKp, rsp.YawKd, rsp.PitchKp, rsp.PitchKd = h.vision.Status()
	}
	return rsp
}

func (h *Hub) sendAgentRsp(raddr *net.UDPAddr, rsp relay.AgentRsp) {
	raw, err := json.Marshal(rsp)
	if err != nil {
		return
	}
	h.sendTo(raddr, relay.ChanAgentRsp, raw)
}

func (h *Hub) broadcastAgentRsp() {
	raw, err := json.Marshal(h.buildAgentRsp(true, ""))
	if err != nil {
		return
	}
	h.broadcastToSubscribers(relay.ChanAgentRsp, raw, false)
}

func (h *Hub) pruneSubsLocked(now time.Time) {
	for k, s := range h.subs {
		if now.Sub(s.lastSeen) > subscriberTTL {
			delete(h.subs, k)
		}
	}
}

func (h *Hub) touchSubscriber(raddr *net.UDPAddr) {
	if raddr == nil {
		return
	}
	now := time.Now()
	h.subMu.Lock()
	key := raddr.String()
	s, ok := h.subs[key]
	if !ok {
		if len(h.subs) >= maxUDPPeers {
			h.pruneSubsLocked(now)
		}
		if len(h.subs) < maxUDPPeers {
			s = &subscriber{addr: raddr, jpegQuality: 70}
			h.subs[key] = s
		}
	}
	if s != nil {
		s.lastSeen = now
	}
	h.subMu.Unlock()
}

func (h *Hub) mediaTxLoop(ctx context.Context) {
	var lastSeq uint64
	for {
		select {
		case <-ctx.Done():
			return
		case <-h.mediaNotify:
		}
		mf, seq, ok := h.mediaSlot.LoadSeq()
		if !ok || seq == lastSeq {
			continue
		}
		lastSeq = seq
		raw, err := relay.EncodeMediaFrame(mf)
		if err != nil {
			continue
		}
		h.broadcastToSubscribers(relay.ChanMediaFrame, raw, true)
	}
}

func (h *Hub) broadcastToSubscribers(ch relay.Channel, payload []byte, videoOnly bool) {
	if h.udpConn == nil {
		return
	}
	now := time.Now()
	var targets []*net.UDPAddr
	hasExpired := false
	h.subMu.RLock()
	for _, s := range h.subs {
		if now.Sub(s.lastSeen) > subscriberTTL {
			hasExpired = true
			continue
		}
		if videoOnly && !s.wantVideo {
			continue
		}
		targets = append(targets, s.addr)
	}
	h.subMu.RUnlock()
	if hasExpired {
		h.subMu.Lock()
		h.pruneSubsLocked(now)
		h.subMu.Unlock()
	}
	if len(targets) == 0 {
		return
	}
	fid := h.udpSeq.Add(1)
	chunks, err := relay.Split(ch, fid, payload, relay.DefaultMTU)
	if err != nil {
		return
	}
	const burstSize = 8
	for _, addr := range targets {
		for start := 0; start < len(chunks); start += burstSize {
			end := start + burstSize
			if end > len(chunks) {
				end = len(chunks)
			}
			// 按小批次持锁发送，避免大 JPEG 分片连续独占 udpMu 阻塞 ChanProtoRx 遥测与急停 RSP。
			h.udpMu.Lock()
			for _, c := range chunks[start:end] {
				_, _ = h.udpConn.WriteToUDP(c, addr)
			}
			h.udpMu.Unlock()
			if end < len(chunks) && ch == relay.ChanMediaFrame {
				time.Sleep(250 * time.Microsecond)
			}
		}
	}
}

func (h *Hub) sendTo(addr *net.UDPAddr, ch relay.Channel, payload []byte) {
	if h.udpConn == nil || addr == nil {
		return
	}
	fid := h.udpSeq.Add(1)
	chunks, err := relay.Split(ch, fid, payload, relay.DefaultMTU)
	if err != nil {
		return
	}
	h.udpMu.Lock()
	defer h.udpMu.Unlock()
	for _, c := range chunks {
		_, _ = h.udpConn.WriteToUDP(c, addr)
	}
}
