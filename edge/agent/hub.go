package main

import (
	"context"
	"encoding/json"
	"fmt"
	"math"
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
	HasDetector() bool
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
	visionCmdStaleTTL    = 550 * time.Millisecond  // 视觉最新控制指令有效期；7~10fps 推理抖动容错，超时自动归零停稳
	visionStartupGrace   = 600 * time.Millisecond  // 切入 OwnerVision 后的起步宽限期，允许首帧推理尚未产出
	maxUDPPeers          = 32                      // 允许同时登记的最大 UDP 订阅对端数，防匿名包耗尽内存
	maxSerialConsecError = 10                      // 串口连续 Poll 错误上限；达到后退出进程交由 systemd/上层重启
)

// stampedVisionCmd 封装视觉线程产出的最新一拍控制指令、生成时刻及其所属控制权代次（用于陈旧度与切权防回放判定）。
type stampedVisionCmd struct {
	cmd follow.Command // 视觉控制律输出的油门、转向与二维云台目标角
	at  time.Time      // 指令生成时间戳（零值表示尚未产出有效视觉指令）
	gen uint64         // 产生该指令时的 Hub.ownerGen 代次
}

// validateVisionConfig 校验 ort 与 !ort 共享的视觉 CLI 覆盖参数范围。
func validateVisionConfig(cfg visionConfig) error {
	if cfg.MaxThrottle >= 0 && cfg.MaxThrottle > 100 {
		return fmt.Errorf("car-agent: -max-throttle must be in [0, 100], got %d", cfg.MaxThrottle)
	}
	if math.IsNaN(cfg.MinScore) || math.IsInf(cfg.MinScore, 0) || (cfg.MinScore >= 0 && (cfg.MinScore == 0 || cfg.MinScore > 1)) {
		return fmt.Errorf("car-agent: -min-score must be in (0, 1], got %v", cfg.MinScore)
	}
	if cfg.ForwardPitch >= 0 && cfg.ForwardPitch > 180 {
		return fmt.Errorf("car-agent: -forward-pitch must be in [0, 180], got %d", cfg.ForwardPitch)
	}
	return nil
}

// applyVisionConfigToParams 将 CLI 显式覆盖参数同步到 follow.Params（供 ort 与单测共用）。
func applyVisionConfigToParams(p *follow.Params, cfg visionConfig) error {
	if err := validateVisionConfig(cfg); err != nil {
		return err
	}
	if cfg.YawSign != 0 {
		p.YawSign = cfg.YawSign
	}
	if cfg.PitchSign != 0 {
		p.PitchSign = cfg.PitchSign
	}
	if cfg.MaxThrottle >= 0 {
		p.MaxThrottle = int8(cfg.MaxThrottle)
	}
	if cfg.MinScore > 0 {
		p.MinScore = cfg.MinScore
	}
	if cfg.ForwardPitch >= 0 {
		p.ForwardPitch = cfg.ForwardPitch
	}
	p.GesturePauseEnabled = cfg.GesturePause
	p.ReacquireTurnEnabled = cfg.ReacquireTurn
	return nil
}

// telemetryToSensorFeedback 将 STM32 10Hz 遥测快照适配为 follow.SensorFeedback（保持 vision/follow 零协议依赖）。
func telemetryToSensorFeedback(tel *protocol.Telemetry) follow.SensorFeedback {
	if tel == nil {
		return follow.SensorFeedback{}
	}
	hasExt := tel.Level != 0 || tel.Flags2 != 0 ||
		tel.PitchDeg != protocol.ANGLE_INVALID ||
		tel.YawDeg != protocol.ANGLE_INVALID ||
		tel.SonarDeg != protocol.ANGLE_INVALID
	return follow.SensorFeedback{
		Valid:          true,
		SonarValid:     tel.DistanceMM != 0xFFFF,
		SonarMM:        tel.DistanceMM,
		SonarDegValid:  tel.SonarDeg != protocol.ANGLE_INVALID,
		SonarDeg:       tel.SonarDeg,
		IRLeft:         tel.IRMask&(1<<0) != 0,
		IRRight:        tel.IRMask&(1<<1) != 0,
		FWObstacle:     tel.Flags&protocol.FLAG_OBSTACLE != 0,
		SteerAckermann: tel.Flags2&protocol.FLAG2_STEER_ACKERMANN != 0,
		HasSteerMode:   hasExt,
	}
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

	ownerMu         sync.RWMutex     // 保护 owner / ownerGen / visionMode / visionLinkReady / pendingRelease 控制权与视觉形态状态
	owner           relay.Owner      // 当前 STM32 运动控制权归属（OwnerPC 或 OwnerVision）
	ownerGen        uint64           // 控制权切换代次，防止视觉发包/退权协程在切权竞态中把旧控制帧误写到串口
	visionMode      relay.VisionMode // 视觉形态（off / stream / detect / track），不变量：VisionTrack ⟺ OwnerVision
	visionLinkReady bool             // 视觉主导下是否已完成对 STM32 的 Offboard + Arm 握手
	pendingRelease  bool             // 是否有待异步执行的有序退权三帧（避免阻塞 udpRxLoop）
	releaseGen      uint64           // 待执行有序退权对应的 ownerGen 代次

	stm32Mu     sync.RWMutex       // 保护最近一帧 STM32 遥测快照
	stm32Tel    protocol.Telemetry // 最近一次从 STM32 解码的 24B 遥测数据
	stm32TelAt  time.Time          // 最近一次收到 STM32 遥测的本地时刻（供 telemetryStaleTTL 判定）
	hasSTM32Tel bool               // 启动后是否收到过至少一帧 STM32 遥测

	visionCmdSlot capture.Slot[stampedVisionCmd] // 无锁最新帧槽：视觉推理线程写，100ms 驱动循环读
	mediaSlot     capture.Slot[relay.MediaFrame] // 无锁最新帧槽：视觉线程写最新 JPEG+Meta，UDP 媒体发送协程读
	mediaNotify   chan struct{}                  // 容量 1 的非阻塞信号量，唤醒 UDP 媒体广播协程
	releaseNotify chan struct{}                  // 容量 1 的非阻塞信号量，唤醒 visionDriveLoop 异步执行有序退权三帧
}

// NewHub 创建车端中枢。保持既有契约：vision 非空且具备检测器时默认 VisionTrack（OwnerVision），
// 无检测器时默认 VisionStream（OwnerPC），无视觉插件时为 VisionOff（OwnerPC）。
func NewHub(car stm32Port, listenAddr string, vision visionHooks) (*Hub, error) {
	initMode := relay.VisionOff
	if vision != nil {
		if vision.HasDetector() {
			initMode = relay.VisionTrack
		} else {
			initMode = relay.VisionStream
		}
	}
	return newHubWithMode(car, listenAddr, vision, initMode)
}

// newHubWithMode 按显式初始视觉形态创建 Hub：仅 VisionTrack 初始持有 OwnerVision，
// VisionOff / VisionStream / VisionDetect 均保持 OwnerPC 且启动阶段不发 Offboard 握手帧。
func newHubWithMode(car stm32Port, listenAddr string, vision visionHooks, initMode relay.VisionMode) (*Hub, error) {
	if vision == nil {
		if initMode != "" && initMode != relay.VisionOff {
			return nil, fmt.Errorf("agent: vision_mode %q requires vision plugin", initMode)
		}
		initMode = relay.VisionOff
	} else {
		if err := validateVisionMode(initMode, vision.HasDetector()); err != nil {
			return nil, fmt.Errorf("agent: %w", err)
		}
	}
	owner := relay.OwnerPC
	if initMode == relay.VisionTrack {
		owner = relay.OwnerVision
	}
	h := &Hub{
		car:           car,
		vision:        vision,
		subs:          make(map[string]*subscriber),
		owner:         owner,
		visionMode:    initMode,
		mediaNotify:   make(chan struct{}, 1),
		releaseNotify: make(chan struct{}, 1),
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

func validateVisionMode(mode relay.VisionMode, hasDetector bool) error {
	switch mode {
	case relay.VisionStream:
		return nil
	case relay.VisionDetect, relay.VisionTrack:
		if !hasDetector {
			return fmt.Errorf("detector not loaded (start agent with -model)")
		}
		return nil
	default:
		return fmt.Errorf("unsupported vision_mode %q (want stream, detect or track)", mode)
	}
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

// VisionMode 返回当前视觉形态（off / stream / detect / track）。
func (h *Hub) VisionMode() relay.VisionMode {
	h.ownerMu.RLock()
	defer h.ownerMu.RUnlock()
	return h.visionMode
}

// downgradeVisionModeLocked 计算从 TRACK 降级后的默认视觉形态（有模型降到 DETECT，无模型降到 STREAM）。
func (h *Hub) downgradeVisionModeLocked() relay.VisionMode {
	if h.vision == nil {
		return relay.VisionOff
	}
	if h.vision.HasDetector() {
		return relay.VisionDetect
	}
	return relay.VisionStream
}

// OwnerGen 返回当前控制权切换代次（供视觉推理线程在推理前捕获，提交时防切权回放）。
func (h *Hub) OwnerGen() uint64 {
	h.ownerMu.RLock()
	defer h.ownerMu.RUnlock()
	return h.ownerGen
}

// scheduleRelease 异步安排一次带代次校验的有序退权三帧，避免在 udpRxLoop 上 Sleep 阻塞急停收包。
func (h *Hub) scheduleRelease(gen uint64) {
	if h.vision == nil {
		return
	}
	select {
	case h.releaseNotify <- struct{}{}:
	default:
	}
}

// sendPCReleaseFrame 在串口写锁内二次校验控制权已切回 PC 且代次仍匹配 gen，
// 防止迟到的退权 Arm(false)/Mode(RC) 或失联补发的 Drive(0,0) 覆盖新一轮视觉武装状态。
// 锁序约定与 sendVisionCarFrame 一致：carMu -> ownerMu.RLock。
func (h *Hub) sendPCReleaseFrame(gen uint64, f protocol.Frame) bool {
	h.carMu.Lock()
	defer h.carMu.Unlock()
	h.ownerMu.RLock()
	ok := h.owner == relay.OwnerPC && h.ownerGen == gen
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

// releaseOffboardToRC 主动退出视觉控车时下发有序退权三帧：Drive(0,0) → Arm(false) → Mode(RC)。
// 不使用 StopFrame（避免锁存 Failsafe 导致红灯与锁死 PS2 十字键云台）；每帧受 gen 校验保护。
func (h *Hub) releaseOffboardToRC(ctx context.Context, gen uint64) {
	frames := []protocol.Frame{
		protocol.DriveFrame(h.nextCarSeq(), 0, 0),
		protocol.ArmFrame(h.nextCarSeq(), false),
		protocol.ModeFrame(h.nextCarSeq(), protocol.MODE_RC),
	}
	for i, f := range frames {
		if !h.sendPCReleaseFrame(gen, f) {
			return
		}
		if i+1 < len(frames) {
			select {
			case <-ctx.Done():
				return
			case <-time.After(15 * time.Millisecond):
			}
		}
	}
}

// SetVisionMode 原子切换视觉形态并维持不变量（VisionTrack ⟺ OwnerVision）。
// 主动从 TRACK 切回 STREAM/DETECT 时同步执行有序退权三帧。
func (h *Hub) SetVisionMode(next relay.VisionMode) error {
	if h.vision == nil {
		return fmt.Errorf("vision plugin is not enabled on this agent")
	}
	if err := validateVisionMode(next, h.vision.HasDetector()); err != nil {
		return err
	}
	nextOwner := relay.OwnerPC
	if next == relay.VisionTrack {
		nextOwner = relay.OwnerVision
	}

	h.ownerMu.Lock()
	prevOwner := h.owner
	prevMode := h.visionMode
	h.owner = nextOwner
	h.visionMode = next
	var releaseGen uint64
	if nextOwner != prevOwner {
		h.ownerGen++
		h.visionLinkReady = false
		if prevOwner == relay.OwnerVision && nextOwner == relay.OwnerPC {
			h.pendingRelease = true
			h.releaseGen = h.ownerGen
			releaseGen = h.ownerGen
		} else {
			h.pendingRelease = false
		}
	}
	changed := nextOwner != prevOwner || next != prevMode
	h.ownerMu.Unlock()

	if nextOwner == relay.OwnerVision && prevOwner != relay.OwnerVision {
		h.visionCmdSlot.Store(stampedVisionCmd{})
		h.vision.ResetTracker()
	}
	if prevOwner == relay.OwnerVision && nextOwner == relay.OwnerPC {
		h.scheduleRelease(releaseGen)
	}
	if changed {
		h.broadcastAgentRsp()
	}
	return nil
}

// SetOwner 切换控制权（兼容 autotune.py）：
//   - OwnerVision：等价于切换至 VisionTrack；
//   - OwnerPC：若当前在 TRACK，降级至 DETECT（无模型则 STREAM）并异步发送有序退权三帧。
func (h *Hub) SetOwner(next relay.Owner) error {
	if next != relay.OwnerPC && next != relay.OwnerVision {
		return fmt.Errorf("unsupported owner %q (want pc or vision)", next)
	}
	if next == relay.OwnerVision {
		if h.vision == nil {
			return fmt.Errorf("vision plugin is not enabled on this agent")
		}
		return h.SetVisionMode(relay.VisionTrack)
	}

	h.ownerMu.Lock()
	prevOwner := h.owner
	prevMode := h.visionMode
	var releaseGen uint64
	if prevOwner == relay.OwnerVision || prevMode == relay.VisionTrack {
		h.owner = relay.OwnerPC
		if prevOwner != relay.OwnerPC {
			h.ownerGen++
			h.pendingRelease = true
			h.releaseGen = h.ownerGen
			releaseGen = h.ownerGen
		}
		h.visionLinkReady = false
		h.visionMode = h.downgradeVisionModeLocked()
	}
	changed := h.owner != prevOwner || h.visionMode != prevMode
	h.ownerMu.Unlock()

	if prevOwner == relay.OwnerVision {
		h.scheduleRelease(releaseGen)
	}
	if changed {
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

// SubmitVisionCommand 由本地视觉跟踪线程每帧调用，按当前控制权代次覆写带时间戳的最新视觉目标指令。
func (h *Hub) SubmitVisionCommand(cmd follow.Command) {
	h.SubmitVisionCommandForGen(h.OwnerGen(), cmd)
}

// SubmitVisionCommandForGen 在 ownerMu.RLock 内校验 gen 与当前 OwnerVision 代次一致后才写入指令槽，
// 根除 TRACK -> STREAM -> TRACK 竞态下迟到推理帧污染新一轮控制会话。
func (h *Hub) SubmitVisionCommandForGen(gen uint64, cmd follow.Command) {
	h.ownerMu.RLock()
	ok := h.owner == relay.OwnerVision && h.ownerGen == gen
	h.ownerMu.RUnlock()
	if !ok {
		return
	}
	h.visionCmdSlot.Store(stampedVisionCmd{cmd: cmd, at: time.Now(), gen: gen})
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
	// 退出前确保安全停车：仅当前持有视觉控车权（OwnerVision）时下发 OffboardStopFrames；
	// STREAM/DETECT/纯中继（OwnerPC）下静默退出，绝不打断正在手操或避障/循迹的小车。
	if h.car != nil && fatalErr == nil && h.Owner() == relay.OwnerVision {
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
				h.dropVisionToPC(gen, false)
				return fmt.Errorf("agent: stm32 serial failed %d consecutive times (exit for supervisor restart): %w", consecErr, err)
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

	var sched follow.LinkSched
	var startupAt time.Time

	for {
		select {
		case <-ctx.Done():
			return
		case <-h.releaseNotify:
		case <-ticker.C:
		}
		h.ownerMu.Lock()
		if h.pendingRelease {
			relGen := h.releaseGen
			h.pendingRelease = false
			h.ownerMu.Unlock()
			h.releaseOffboardToRC(ctx, relGen)
			continue
		}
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
			sched.Reset()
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
			// 仅在遥测失联时补发 Drive(0,0)；若遥测新鲜且 STM32 已自行离开 Offboard（如 PS2 切入 AUTO_AVOID/AUTO_LINE），
			// 严禁下发 Mode(RC) 或 Drive(0,0) 干扰操作员当前模式。
			telStale := !hasTel || now.Sub(telAt) > telemetryStaleTTL
			if telStale || !tel.OffboardHealthy() {
				h.dropVisionToPC(gen, telStale)
				continue
			}
		}

		stamped, ok := h.visionCmdSlot.Load()
		var cmd follow.Command
		if ok && stamped.gen == gen && !stamped.at.IsZero() && now.Sub(stamped.at) <= visionCmdStaleTTL {
			cmd = stamped.cmd
		}
		// 推理卡顿/无新帧超过 visionCmdStaleTTL（550ms）或代次不匹配时强制归零底盘指令；云台保持当前朝向（PitchSet/YawSet 皆假则不发云台帧），绝不喂陈旧速度。
		sendDrive, sendGimbal, sendPing := sched.Step(now, cmd)
		if sendDrive {
			if !h.sendVisionCarFrame(gen, protocol.DriveFrame(h.nextCarSeq(), cmd.Throttle, cmd.Turn)) {
				continue
			}
		}
		if sendGimbal {
			pitch, yaw, dual := cmd.GimbalAngles()
			if !dual {
				// 单轴模式（TrackChassis）仍走双轴云台帧并保持水平 90° 居中，
				// 避免 CMD_STEERING_ANGLE(0x01) 在 akeman 上误驱动 ch0 前轮转向或在 arcade 上报 UNSUPPORTED。
				yaw = 90
			}
			f := protocol.GimbalFrame(h.nextCarSeq(), pitch, yaw)
			if !h.sendVisionCarFrame(gen, f) {
				continue
			}
		}
		if sendPing {
			if !h.sendVisionCarFrame(gen, protocol.PingFrame(h.nextCarSeq())) {
				continue
			}
		}
	}
}

// dropVisionToPC 被动打断退权：原子切回 OwnerPC 并降级至 DETECT（无模型则 STREAM），
// 严禁下发 Mode(RC)，避免覆盖操作员通过 PS2 刚切入的 AUTO_AVOID / AUTO_LINE。
func (h *Hub) dropVisionToPC(gen uint64, sendDriveZero bool) {
	h.ownerMu.Lock()
	changed := h.owner == relay.OwnerVision && h.ownerGen == gen
	var nextGen uint64
	if changed {
		h.owner = relay.OwnerPC
		h.ownerGen++
		nextGen = h.ownerGen
		h.pendingRelease = false
		h.visionLinkReady = false
		h.visionMode = h.downgradeVisionModeLocked()
	}
	h.ownerMu.Unlock()
	if changed {
		if sendDriveZero {
			h.sendPCReleaseFrame(nextGen, protocol.DriveFrame(h.nextCarSeq(), 0, 0))
		}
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
			prevMode := h.visionMode
			h.owner = relay.OwnerPC
			h.ownerGen++
			h.pendingRelease = false
			h.visionLinkReady = false
			if h.visionMode == relay.VisionTrack {
				h.visionMode = h.downgradeVisionModeLocked()
			}
			changed := prevOwner != relay.OwnerPC || h.visionMode != prevMode
			h.ownerMu.Unlock()
			_ = h.sendCarFrame(fr)
			if changed {
				h.broadcastAgentRsp()
			}
			continue
		}

		// 1b. 安全撤防抢占（TYPE_REQ 的 System.SetReady(0)）：任意状态（含 OwnerVision）均可安全撤防，
		// 原子切回 OwnerPC、递增 ownerGen、降级 VisionTrack、清 pendingRelease/visionLinkReady；
		// 从视觉接管抢占时先发 Drive(0,0) 清零速度，再透传原 SetReady(0)（不锁存 Failsafe）并广播 AgentRsp。
		if fr.Type == protocol.TYPE_REQ &&
			fr.Dev == protocol.DEV_SYSTEM &&
			fr.Cmd == protocol.CMD_SYSTEM_SET_READY &&
			fr.Len >= 1 && fr.Payload[0] == 0 {
			h.ownerMu.Lock()
			prevOwner := h.owner
			prevMode := h.visionMode
			h.owner = relay.OwnerPC
			h.ownerGen++
			h.pendingRelease = false
			h.visionLinkReady = false
			if h.visionMode == relay.VisionTrack {
				h.visionMode = h.downgradeVisionModeLocked()
			}
			changed := prevOwner != relay.OwnerPC || h.visionMode != prevMode
			h.ownerMu.Unlock()
			if prevOwner == relay.OwnerVision {
				_ = h.sendCarFrame(protocol.DriveFrame(h.nextCarSeq(), 0, 0))
			}
			_ = h.sendCarFrame(fr)
			if changed {
				h.broadcastAgentRsp()
			}
			continue
		}

		// 2. 控制权仲裁（白名单）：视觉闭环主导时，仅放行明确只读请求，拒绝一切运动/舵机/调参写命令并回 RESULT_BUSY。
		// 在 OwnerPC 下转发非只读帧前，原子清除在途 pendingRelease 并递增 ownerGen，
		// 彻底作废 30ms 退权队列中未发出的 Arm(false)/Mode(RC) 帧，防止误杀 PC 新建会话。
		readOnly := isReadOnlyFrame(fr)
		h.ownerMu.Lock()
		if h.owner == relay.OwnerVision && !readOnly {
			h.ownerMu.Unlock()
			h.replyProtoBusy(fr, raddr)
			continue
		}
		if h.owner == relay.OwnerPC && !readOnly {
			h.pendingRelease = false
			h.ownerGen++
		}
		h.ownerMu.Unlock()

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

func hasTuningFields(cmd relay.AgentCmd) bool {
	return cmd.TrackMode != "" || cmd.YawKp != nil || cmd.YawKd != nil || cmd.PitchKp != nil || cmd.PitchKd != nil
}

func (h *Hub) handleAgentCmd(raw []byte, raddr *net.UDPAddr) {
	var cmd relay.AgentCmd
	if err := json.Unmarshal(raw, &cmd); err != nil {
		h.sendAgentRsp(raddr, h.buildAgentRsp(false, err.Error()))
		return
	}
	switch cmd.Op {
	case relay.OpSubscribe:
		now := time.Now()
		h.subMu.Lock()
		if s := h.touchSubscriberLocked(raddr, now); s != nil {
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
		if cmd.VisionMode != "" {
			if err := validateVisionMode(cmd.VisionMode, h.vision.HasDetector()); err != nil {
				h.sendAgentRsp(raddr, h.buildAgentRsp(false, err.Error()))
				return
			}
		}
		if hasTuningFields(cmd) {
			if !h.vision.HasDetector() {
				h.sendAgentRsp(raddr, h.buildAgentRsp(false, "detector not loaded (start agent with -model)"))
				return
			}
			if err := h.vision.ApplyTuning(cmd); err != nil {
				h.sendAgentRsp(raddr, h.buildAgentRsp(false, err.Error()))
				return
			}
		}
		if cmd.VisionMode != "" {
			if err := h.SetVisionMode(cmd.VisionMode); err != nil {
				h.sendAgentRsp(raddr, h.buildAgentRsp(false, err.Error()))
				return
			}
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
	h.ownerMu.RLock()
	owner := h.owner
	vmode := h.visionMode
	h.ownerMu.RUnlock()
	rsp := relay.AgentRsp{
		OK:         ok,
		Error:      errMsg,
		Owner:      owner,
		HasVision:  h.vision != nil,
		VisionMode: vmode,
	}
	if h.vision != nil {
		rsp.HasDetector = h.vision.HasDetector()
		if rsp.HasDetector {
			rsp.TrackMode, rsp.YawKp, rsp.YawKd, rsp.PitchKp, rsp.PitchKd = h.vision.Status()
		}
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
	h.touchSubscriberLocked(raddr, now)
	h.subMu.Unlock()
}

func (h *Hub) touchSubscriberLocked(raddr *net.UDPAddr, now time.Time) *subscriber {
	if raddr == nil {
		return nil
	}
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
	return s
}

func (h *Hub) mediaTxLoop(ctx context.Context) {
	var lastSeq uint64
	var lastErrLog time.Time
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
			if lastErrLog.IsZero() || time.Since(lastErrLog) >= 5*time.Second {
				fmt.Printf("agent: encode media frame failed: %v\n", err)
				lastErrLog = time.Now()
			}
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
