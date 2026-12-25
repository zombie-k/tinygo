package main

import (
	"context"
	"encoding/json"
	"errors"
	"net"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
	"github.com/zombie-k/tinygo/vision/follow"
)

type fakeCar struct {
	mu      sync.Mutex
	sent    []protocol.Frame
	rxCh    chan protocol.Frame
	seq     atomic.Uint32
	pollErr atomic.Pointer[error]
	sendErr atomic.Pointer[error]
}

func newFakeCar() *fakeCar {
	return &fakeCar{rxCh: make(chan protocol.Frame, 32)}
}

func (f *fakeCar) Send(fr protocol.Frame) error {
	if ep := f.sendErr.Load(); ep != nil {
		return *ep
	}
	f.mu.Lock()
	f.sent = append(f.sent, fr)
	f.mu.Unlock()
	return nil
}

func (f *fakeCar) Poll(wait time.Duration) (protocol.Frame, bool, error) {
	if ep := f.pollErr.Load(); ep != nil {
		return protocol.Frame{}, false, *ep
	}
	select {
	case fr := <-f.rxCh:
		return fr, true, nil
	case <-time.After(wait):
		return protocol.Frame{}, false, nil
	}
}

func (f *fakeCar) NextSeq() uint8 { return uint8(f.seq.Add(1)) }
func (f *fakeCar) Close() error   { return nil }

func (f *fakeCar) Sent() []protocol.Frame {
	f.mu.Lock()
	defer f.mu.Unlock()
	out := make([]protocol.Frame, len(f.sent))
	copy(out, f.sent)
	return out
}

type fakeVision struct {
	mu          sync.Mutex
	hasDetector bool
	trackMode   string
	yawKp       float64
	resets      int
	tuneErr     error
	started     chan struct{}
	stopped     chan struct{}
}

func (v *fakeVision) HasDetector() bool { return v.hasDetector }
func (v *fakeVision) Status() (string, float64, float64, float64, float64) {
	v.mu.Lock()
	defer v.mu.Unlock()
	return v.trackMode, v.yawKp, 14, 50, 10
}
func (v *fakeVision) ApplyTuning(cmd relay.AgentCmd) error {
	v.mu.Lock()
	defer v.mu.Unlock()
	if v.tuneErr != nil {
		return v.tuneErr
	}
	if cmd.TrackMode != "" {
		v.trackMode = cmd.TrackMode
	}
	if cmd.YawKp != nil {
		v.yawKp = *cmd.YawKp
	}
	return nil
}
func (v *fakeVision) ResetTracker() {
	v.mu.Lock()
	v.resets++
	v.mu.Unlock()
}
func (v *fakeVision) Start(ctx context.Context, _ *Hub) <-chan error {
	errCh := make(chan error, 1)
	if v.started != nil {
		close(v.started)
	}
	go func() {
		<-ctx.Done()
		if v.stopped != nil {
			close(v.stopped)
		}
		errCh <- ctx.Err()
	}()
	return errCh
}
func (v *fakeVision) Close() error { return nil }

func TestSerialDisconnectCancelsVisionWithoutDeadlock(t *testing.T) {
	car := newFakeCar()
	e := errors.New("usb serial unplugged")
	car.pollErr.Store(&e)

	fv := &fakeVision{hasDetector: true, trackMode: "gimbal", started: make(chan struct{}), stopped: make(chan struct{})}
	hub, err := newHubWithMode(car, "", fv, relay.VisionTrack)
	if err != nil {
		t.Fatal(err)
	}

	done := make(chan error, 1)
	go func() {
		done <- runSession(context.Background(), hub, fv)
	}()

	select {
	case runErr := <-done:
		if runErr == nil {
			t.Fatal("expected serial fatal error from runSession")
		}
	case <-time.After(2 * time.Second):
		t.Fatal("DEADLOCK: runSession hung after serial disconnect")
	}
	select {
	case <-fv.stopped:
	default:
		t.Fatal("vision runner was not cancelled on serial disconnect")
	}
}

func TestSendControlledFrameFenceAndTxErrorCounter(t *testing.T) {
	car := newFakeCar()
	fv := &fakeVision{hasDetector: true, trackMode: "gimbal"}
	hub, err := newHubWithMode(car, "", fv, relay.VisionTrack)
	if err != nil {
		t.Fatal(err)
	}
	gen := hub.OwnerGen()

	// 错误 owner 或陈旧 gen 必须被原子拦截
	if hub.sendControlledFrame(relay.OwnerPC, gen, protocol.DriveFrame(1, 20, 0)) {
		t.Fatal("expected wrong owner to be blocked")
	}
	if hub.sendControlledFrame(relay.OwnerVision, gen+1, protocol.DriveFrame(2, 20, 0)) {
		t.Fatal("expected stale/future gen to be blocked")
	}
	if len(car.Sent()) != 0 {
		t.Fatalf("blocked frames leaked to serial: %+v", car.Sent())
	}

	// 串口发送报错须计入 TxErrors()
	txErr := errors.New("serial write failed")
	car.sendErr.Store(&txErr)
	if !hub.sendControlledFrame(relay.OwnerVision, gen, protocol.DriveFrame(3, 10, 0)) {
		t.Fatal("matching token should pass fence")
	}
	if hub.TxErrors() != 1 {
		t.Fatalf("TxErrors = %d, want 1", hub.TxErrors())
	}
}

func TestActiveReleaseThreeFramesAndPCCancelsPendingRelease(t *testing.T) {
	car := newFakeCar()
	fv := &fakeVision{hasDetector: true, trackMode: "gimbal"}
	hub, err := newHubWithMode(car, "127.0.0.1:0", fv, relay.VisionTrack)
	if err != nil {
		t.Fatal(err)
	}

	// 1. 主动退权：SetOwner(OwnerPC) 后 visionDriveLoop 应依次发 Drive(0,0) -> Arm(false) -> Mode(RC)
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	go func() { done <- hub.Run(ctx) }()

	// 先喂健康遥测保证不会触发被动降级
	tel := protocol.Telemetry{Mode: protocol.MODE_OFFBOARD, Flags: protocol.FLAG_ARMED}
	car.rxCh <- protocol.EncodeTelemetry(tel, 1)
	time.Sleep(40 * time.Millisecond)

	if err := hub.SetOwner(relay.OwnerPC); err != nil {
		t.Fatal(err)
	}
	time.Sleep(120 * time.Millisecond)
	cancel()
	<-done

	sent := car.Sent()
	var sawDrive0, sawArmFalse, sawModeRC bool
	for _, fr := range sent {
		if fr.Dev == protocol.DEV_CHASSIS && fr.Cmd == protocol.CMD_CHASSIS_DRIVE && fr.Payload[0] == 0 && fr.Payload[1] == 0 {
			sawDrive0 = true
		}
		if fr.Dev == protocol.DEV_SYSTEM && fr.Cmd == protocol.CMD_SYSTEM_SET_READY && fr.Len == 1 && fr.Payload[0] == 0 {
			sawArmFalse = true
		}
		if fr.Dev == protocol.DEV_SYSTEM && fr.Cmd == protocol.CMD_SYSTEM_SET_MODE && fr.Len == 1 && protocol.Mode(fr.Payload[0]) == protocol.MODE_RC {
			sawModeRC = true
		}
	}
	if !sawDrive0 || !sawArmFalse || !sawModeRC {
		t.Fatalf("active release missing frames: drive0=%v armFalse=%v modeRC=%v", sawDrive0, sawArmFalse, sawModeRC)
	}

	// 2. OwnerPC 写帧取消在途 pendingRelease
	hub2, err := newHubWithMode(newFakeCar(), "", fv, relay.VisionTrack)
	if err != nil {
		t.Fatal(err)
	}
	_ = hub2.SetOwner(relay.OwnerPC)
	var enc [protocol.MAX_FRAME]byte
	n := protocol.Encode(protocol.DriveFrame(1, 20, 0), enc[:])
	hub2.handleProtoTx(enc[:n], nil)
	hub2.ownerMu.RLock()
	pending := hub2.pendingRelease
	hub2.ownerMu.RUnlock()
	if pending {
		t.Fatal("PC write frame did not cancel pendingRelease")
	}
}

func TestSafeDisarmPreemptionAndPassiveDropNoModeRC(t *testing.T) {
	car := newFakeCar()
	fv := &fakeVision{hasDetector: true, trackMode: "gimbal"}
	hub, err := newHubWithMode(car, "", fv, relay.VisionTrack)
	if err != nil {
		t.Fatal(err)
	}

	// CMD_SYSTEM_SET_READY(0) 从 OwnerVision 安全抢占：先发 Drive(0,0) 再透传 SetReady(0)，不发 StopFrame
	var enc [protocol.MAX_FRAME]byte
	n := protocol.Encode(protocol.ArmFrame(5, false), enc[:])
	hub.handleProtoTx(enc[:n], nil)
	if hub.Owner() != relay.OwnerPC || hub.VisionMode() != relay.VisionDetect {
		t.Fatalf("after SetReady(0): owner=%s mode=%s", hub.Owner(), hub.VisionMode())
	}
	sent := car.Sent()
	if len(sent) != 2 || sent[0].Cmd != protocol.CMD_CHASSIS_DRIVE || sent[1].Cmd != protocol.CMD_SYSTEM_SET_READY {
		t.Fatalf("unexpected preemption frames: %+v", sent)
	}

	// 被动打断降级（dropVisionToPC）：严禁下发 Mode(RC)
	car2 := newFakeCar()
	hub2, _ := newHubWithMode(car2, "", fv, relay.VisionTrack)
	hub2.dropVisionToPC(hub2.OwnerGen(), false)
	if hub2.Owner() != relay.OwnerPC || len(car2.Sent()) != 0 {
		t.Fatalf("passive drop should not emit Mode(RC): owner=%s sent=%+v", hub2.Owner(), car2.Sent())
	}
}

func TestOpSetVisionSingleReplyValidateFirstAndResetClearsCmdSlot(t *testing.T) {
	car := newFakeCar()
	fv := &fakeVision{hasDetector: true, trackMode: "gimbal", yawKp: 65}
	hub, err := newHubWithMode(car, "127.0.0.1:0", fv, relay.VisionTrack)
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	done := make(chan error, 1)
	go func() { done <- hub.Run(ctx) }()
	defer func() {
		cancel()
		<-done
	}()

	// 写入一条视觉指令到槽，测试 OpResetTracker 必须同步清空
	if !hub.SubmitVisionCommandForGen(hub.OwnerGen(), follow.Command{Throttle: 30}) {
		t.Fatal("SubmitVisionCommandForGen failed")
	}

	raddr, _ := net.ResolveUDPAddr("udp", hub.LocalUDPAddr())
	cli, err := net.DialUDP("udp", nil, raddr)
	if err != nil {
		t.Fatal(err)
	}
	defer cli.Close()

	sendCmd := func(cmd relay.AgentCmd) []relay.AgentRsp {
		raw, _ := json.Marshal(cmd)
		chunks, _ := relay.Split(relay.ChanAgentCmd, 1, raw, relay.DefaultMTU)
		_, _ = cli.Write(chunks[0])
		var rsps []relay.AgentRsp
		buf := make([]byte, relay.MaxPacketBytes)
		_ = cli.SetReadDeadline(time.Now().Add(120 * time.Millisecond))
		for {
			n, err := cli.Read(buf)
			if err != nil {
				break
			}
			pkt, err := relay.DecodeChunk(buf[:n])
			if err != nil || pkt.Channel != relay.ChanAgentRsp {
				continue
			}
			var r relay.AgentRsp
			if json.Unmarshal(pkt.Payload, &r) == nil {
				rsps = append(rsps, r)
			}
		}
		return rsps
	}

	// 1. OpResetTracker 清空 visionCmdSlot 并回显 req_id
	rsps := sendCmd(relay.AgentCmd{ReqID: 11, Op: relay.OpResetTracker})
	if len(rsps) != 1 || rsps[0].ReqID != 11 || !rsps[0].OK {
		t.Fatalf("OpResetTracker responses = %+v", rsps)
	}
	if _, ok := hub.visionCmdSlot.Load(); ok {
		t.Fatal("OpResetTracker did not synchronously clear visionCmdSlot")
	}

	// 2. OpSetVision 调参校验失败时不得修改 VisionMode
	fv.mu.Lock()
	fv.tuneErr = errors.New("bad gain")
	fv.mu.Unlock()
	rsps = sendCmd(relay.AgentCmd{ReqID: 12, Op: relay.OpSetVision, VisionMode: relay.VisionDetect, TrackMode: "cascade"})
	if len(rsps) != 1 || rsps[0].OK || rsps[0].ReqID != 12 {
		t.Fatalf("failed OpSetVision responses = %+v", rsps)
	}
	if hub.VisionMode() != relay.VisionTrack {
		t.Fatalf("failed OpSetVision partially mutated mode to %s", hub.VisionMode())
	}

	// 3. OpSetVision 合法切换模式只回 1 个 AgentRsp（不重复回包！）
	fv.mu.Lock()
	fv.tuneErr = nil
	fv.mu.Unlock()
	rsps = sendCmd(relay.AgentCmd{ReqID: 13, Op: relay.OpSetVision, VisionMode: relay.VisionDetect})
	if len(rsps) != 1 || !rsps[0].OK || rsps[0].ReqID != 13 || rsps[0].VisionMode != relay.VisionDetect {
		t.Fatalf("OpSetVision must send exactly 1 rsp, got %+v", rsps)
	}
}

func TestTelemetryV2ToSensorFeedback(t *testing.T) {
	tel := protocol.Telemetry{
		DistanceMM: 750,
		SensorBits: protocol.PackSensorBits(protocol.SENSOR_IR_LEFT, 0x04),
		Flags:      protocol.FLAG_OBSTACLE,
		Flags2:     protocol.PackFlags2(true, false, protocol.MANEUVER_IDLE),
		SonarDeg:   90,
	}
	fb := telemetryToSensorFeedback(&tel)
	if !fb.Valid || !fb.SonarValid || fb.SonarMM != 750 || !fb.IRLeft || fb.IRRight || !fb.FWObstacle || !fb.SteerAckermann || !fb.HasSteerMode {
		t.Fatalf("unexpected SensorFeedback: %+v", fb)
	}
	telInvalid := protocol.Telemetry{DistanceMM: protocol.DISTANCE_INVALID, SonarDeg: protocol.ANGLE_INVALID}
	fbInv := telemetryToSensorFeedback(&telInvalid)
	if fbInv.SonarValid || fbInv.SonarDegValid {
		t.Fatalf("expected invalid sonar/deg: %+v", fbInv)
	}
}
