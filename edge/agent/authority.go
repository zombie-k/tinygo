package main

import (
	"context"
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

// visionHooks 是可选视觉插件向 Hub 暴露的在线调参/复位钩子。
type visionHooks interface {
	HasDetector() bool
	Status() (trackMode string, yawKp, yawKd, pitchKp, pitchKd float64)
	ApplyTuning(cmd relay.AgentCmd) error
	ResetTracker()
}

const (
	subscriberTTL        = 3500 * time.Millisecond
	telemetryStaleTTL    = 1500 * time.Millisecond
	visionCmdStaleTTL    = 550 * time.Millisecond
	visionStartupGrace   = 600 * time.Millisecond
	maxUDPPeers          = 32
	maxSerialConsecError = 10
)

// stampedVisionCmd 封装视觉线程产出的最新一拍控制指令、生成时刻及采图前捕获的控制权代次 ownerGen。
type stampedVisionCmd struct {
	cmd follow.Command
	at  time.Time
	gen uint64
}

// Hub 是树莓派车端边缘中枢，将串口桥接、控制权仲裁、UDP 中继与 100Hz 视觉驱动清晰拆解：
//   - authority.go    ：Owner / VisionMode / ownerGen 状态机与异步有序退权
//   - serial_bridge.go：统一受控串口写入（严格 carMu -> ownerMu.RLock 锁序）与遥测缓存
//   - udp_relay.go    ：UDP 订阅、控制面 req_id 应答与媒体帧广播
//   - vision_driver.go：Hub.Run 生命周期与 100Hz 视觉驱动循环
type Hub struct {
	car      stm32Port
	carMu    sync.Mutex // 锁序第一级：全包唯一嵌套锁序 carMu -> ownerMu.RLock
	txErrors atomic.Uint64
	vision   visionHooks

	udpConn *net.UDPConn
	udpMu   sync.Mutex
	udpSeq  atomic.Uint32
	subMu   sync.RWMutex
	subs    map[string]*subscriber

	ownerMu         sync.RWMutex // 锁序第二级：严禁在持有 ownerMu 时再获取 carMu
	owner           relay.Owner
	ownerGen        uint64
	visionMode      relay.VisionMode
	visionLinkReady bool
	pendingRelease  bool
	releaseGen      uint64

	stm32Mu     sync.RWMutex
	stm32Tel    protocol.Telemetry
	stm32TelAt  time.Time
	hasSTM32Tel bool

	visionCmdSlot capture.Slot[stampedVisionCmd]
	mediaSlot     capture.Slot[relay.MediaFrame]
	mediaNotify   chan struct{}
	releaseNotify chan struct{}
}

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

// telemetryToSensorFeedback 将 Protocol v2 24B 遥测适配为 follow.SensorFeedback。
func telemetryToSensorFeedback(tel *protocol.Telemetry) follow.SensorFeedback {
	if tel == nil {
		return follow.SensorFeedback{}
	}
	ir := tel.IRMask()
	return follow.SensorFeedback{
		Valid:          true,
		SonarValid:     tel.DistanceMM != protocol.DISTANCE_INVALID,
		SonarMM:        tel.DistanceMM,
		SonarDegValid:  tel.SonarDeg != protocol.ANGLE_INVALID,
		SonarDeg:       tel.SonarDeg,
		IRLeft:         ir&protocol.SENSOR_IR_LEFT != 0,
		IRRight:        ir&protocol.SENSOR_IR_RIGHT != 0,
		FWObstacle:     tel.Flags&protocol.FLAG_OBSTACLE != 0,
		SteerAckermann: tel.Flags2&protocol.FLAG2_STEER_ACKERMANN != 0,
		HasSteerMode:   true,
	}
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

func newHubWithMode(car stm32Port, listenAddr string, vision visionHooks, initMode relay.VisionMode) (*Hub, error) {
	if vision == nil {
		if initMode != "" && initMode != relay.VisionOff {
			return nil, fmt.Errorf("agent: vision_mode %q requires vision plugin", initMode)
		}
		initMode = relay.VisionOff
	} else if err := validateVisionMode(initMode, vision.HasDetector()); err != nil {
		return nil, fmt.Errorf("agent: %w", err)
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

func (h *Hub) Owner() relay.Owner {
	h.ownerMu.RLock()
	defer h.ownerMu.RUnlock()
	return h.owner
}

func (h *Hub) VisionMode() relay.VisionMode {
	h.ownerMu.RLock()
	defer h.ownerMu.RUnlock()
	return h.visionMode
}

func (h *Hub) OwnerGen() uint64 {
	h.ownerMu.RLock()
	defer h.ownerMu.RUnlock()
	return h.ownerGen
}

func (h *Hub) downgradeVisionModeLocked() relay.VisionMode {
	if h.vision == nil {
		return relay.VisionOff
	}
	if h.vision.HasDetector() {
		return relay.VisionDetect
	}
	return relay.VisionStream
}

func (h *Hub) scheduleRelease() {
	if h.vision == nil {
		return
	}
	select {
	case h.releaseNotify <- struct{}{}:
	default:
	}
}

// releaseOffboardToRC 主动退权有序三帧：Drive(0,0) -> Arm(false) -> Mode(RC)，每帧受 gen 代际令牌保护。
func (h *Hub) releaseOffboardToRC(ctx context.Context, gen uint64) {
	frames := []protocol.Frame{
		protocol.DriveFrame(h.nextCarSeq(), 0, 0),
		protocol.ArmFrame(h.nextCarSeq(), false),
		protocol.ModeFrame(h.nextCarSeq(), protocol.MODE_RC),
	}
	for i, f := range frames {
		if !h.sendControlledFrame(relay.OwnerPC, gen, f) {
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

// SetVisionMode 原子切换视觉形态并维持不变量（VisionTrack <=> OwnerVision），并广播状态变更。
func (h *Hub) SetVisionMode(next relay.VisionMode) error {
	changed, err := h.setVisionModeInternal(next)
	if err != nil {
		return err
	}
	if changed {
		h.broadcastAgentRspExcept(nil)
	}
	return nil
}

func (h *Hub) setVisionModeInternal(next relay.VisionMode) (bool, error) {
	if h.vision == nil {
		return false, fmt.Errorf("vision plugin is not enabled on this agent")
	}
	if err := validateVisionMode(next, h.vision.HasDetector()); err != nil {
		return false, err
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
	if nextOwner != prevOwner {
		h.ownerGen++
		h.visionLinkReady = false
		if prevOwner == relay.OwnerVision && nextOwner == relay.OwnerPC {
			h.pendingRelease = true
			h.releaseGen = h.ownerGen
		} else {
			h.pendingRelease = false
		}
	}
	changed := nextOwner != prevOwner || next != prevMode
	h.ownerMu.Unlock()

	if nextOwner == relay.OwnerVision && prevOwner != relay.OwnerVision {
		h.ClearVisionCommand()
		h.vision.ResetTracker()
	}
	if prevOwner == relay.OwnerVision && nextOwner == relay.OwnerPC {
		h.scheduleRelease()
	}
	return changed, nil
}

// SetOwner 切换控制权（PC <-> Vision）；对外广播变更。
func (h *Hub) SetOwner(next relay.Owner) error {
	changed, err := h.setOwnerInternal(next)
	if err != nil {
		return err
	}
	if changed {
		h.broadcastAgentRspExcept(nil)
	}
	return nil
}

func (h *Hub) setOwnerInternal(next relay.Owner) (bool, error) {
	if next != relay.OwnerPC && next != relay.OwnerVision {
		return false, fmt.Errorf("unsupported owner %q (want pc or vision)", next)
	}
	if next == relay.OwnerVision {
		return h.setVisionModeInternal(relay.VisionTrack)
	}

	h.ownerMu.Lock()
	prevOwner := h.owner
	prevMode := h.visionMode
	if prevOwner == relay.OwnerVision || prevMode == relay.VisionTrack {
		h.owner = relay.OwnerPC
		if prevOwner != relay.OwnerPC {
			h.ownerGen++
			h.pendingRelease = true
			h.releaseGen = h.ownerGen
		}
		h.visionLinkReady = false
		h.visionMode = h.downgradeVisionModeLocked()
	}
	changed := h.owner != prevOwner || h.visionMode != prevMode
	h.ownerMu.Unlock()

	if prevOwner == relay.OwnerVision {
		h.scheduleRelease()
	}
	return changed, nil
}

// dropVisionToPC 被动打断降级：原子切回 OwnerPC 并降级 VisionMode，严禁下发 Mode(RC)。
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
			h.sendControlledFrame(relay.OwnerPC, nextGen, protocol.DriveFrame(h.nextCarSeq(), 0, 0))
		}
		h.broadcastAgentRspExcept(nil)
	}
}

// ClearVisionCommand 同步清空最新视觉控制指令槽（OpResetTracker 或重入 TRACK 时调用，防旧油门残留）。
func (h *Hub) ClearVisionCommand() {
	h.visionCmdSlot.Clear()
}

// SubmitVisionCommandForGen 强制校验采图前捕获的 gen 与当前 OwnerVision 代次一致后才写入指令槽。
func (h *Hub) SubmitVisionCommandForGen(gen uint64, cmd follow.Command) bool {
	h.ownerMu.RLock()
	ok := h.owner == relay.OwnerVision && h.ownerGen == gen
	h.ownerMu.RUnlock()
	if !ok {
		return false
	}
	h.visionCmdSlot.Store(stampedVisionCmd{cmd: cmd, at: time.Now(), gen: gen})
	return true
}
