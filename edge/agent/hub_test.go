package main

import (
	"bytes"
	"context"
	"encoding/json"
	"errors"
	"net"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
	"github.com/zombie-k/tinygo/pkg/transport"
	"github.com/zombie-k/tinygo/vision/follow"
)

type fakeCarPort struct {
	mu     sync.Mutex
	sent   []protocol.Frame
	rxCh   chan protocol.Frame
	seq    uint8
	closed bool
}

func newFakeCarPort() *fakeCarPort {
	return &fakeCarPort{rxCh: make(chan protocol.Frame, 32)}
}

func (f *fakeCarPort) Send(fr protocol.Frame) error {
	f.mu.Lock()
	f.sent = append(f.sent, fr)
	f.mu.Unlock()
	// 自动模拟 STM32 对所有 REQ 回 OK RSP
	if fr.Type == protocol.TYPE_REQ {
		rsp := protocol.Frame{
			Type:    protocol.TYPE_RSP,
			Dev:     fr.Dev,
			Cmd:     fr.Cmd,
			Seq:     fr.Seq,
			Len:     1,
			Payload: [protocol.MAX_PAYLOAD]byte{protocol.RESULT_OK},
		}
		select {
		case f.rxCh <- rsp:
		default:
		}
	}
	return nil
}

func (f *fakeCarPort) Poll(wait time.Duration) (protocol.Frame, bool, error) {
	select {
	case fr := <-f.rxCh:
		return fr, true, nil
	case <-time.After(wait):
		return protocol.Frame{}, false, nil
	}
}

func (f *fakeCarPort) NextSeq() uint8 {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.seq++
	return f.seq
}

func (f *fakeCarPort) Close() error {
	f.mu.Lock()
	f.closed = true
	f.mu.Unlock()
	return nil
}

func (f *fakeCarPort) lastSent() (protocol.Frame, bool) {
	f.mu.Lock()
	defer f.mu.Unlock()
	if len(f.sent) == 0 {
		return protocol.Frame{}, false
	}
	return f.sent[len(f.sent)-1], true
}

type fakeVisionHooks struct {
	mu         sync.Mutex
	noDetector bool
	trackMode  string
	yawKp      float64
	yawKd      float64
	pitchKp    float64
	pitchKd    float64
	resets     int
}

func (v *fakeVisionHooks) HasDetector() bool {
	return !v.noDetector
}

func (v *fakeVisionHooks) Status() (string, float64, float64, float64, float64) {
	v.mu.Lock()
	defer v.mu.Unlock()
	return v.trackMode, v.yawKp, v.yawKd, v.pitchKp, v.pitchKd
}

func (v *fakeVisionHooks) ApplyTuning(cmd relay.AgentCmd) error {
	v.mu.Lock()
	defer v.mu.Unlock()
	if cmd.TrackMode != "" {
		v.trackMode = cmd.TrackMode
	}
	if cmd.YawKp != nil {
		v.yawKp = *cmd.YawKp
	}
	if cmd.YawKd != nil {
		v.yawKd = *cmd.YawKd
	}
	if cmd.PitchKp != nil {
		v.pitchKp = *cmd.PitchKp
	}
	if cmd.PitchKd != nil {
		v.pitchKd = *cmd.PitchKd
	}
	return nil
}

func (v *fakeVisionHooks) ResetTracker() {
	v.mu.Lock()
	v.resets++
	v.mu.Unlock()
}

func TestHubRelayArbitrationStopPreemptAndLiveTuning(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal", yawKp: 65, yawKd: 14, pitchKp: 50, pitchKd: 10}
	hub, err := NewHub(car, "127.0.0.1:0", vh)
	if err != nil {
		t.Fatalf("NewHub: %v", err)
	}
	if hub.Owner() != relay.OwnerVision {
		t.Fatalf("expected default owner=vision, got %s", hub.Owner())
	}

	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	// 通过 pkg/transport 的 udp:// 透明连接 Hub
	pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
	if err != nil {
		t.Fatalf("transport.Open udp: %v", err)
	}
	defer pc.Close()

	// 1. 视觉主导期间，只读 Ping 放行，但运动指令 Drive 必须被仲裁拒绝（RESULT_BUSY）
	rsp, err := pc.Request(protocol.PingFrame(pc.NextSeq()))
	if err != nil || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("ping failed under vision owner: rsp=%+v err=%v", rsp, err)
	}
	rsp, err = pc.Request(protocol.DriveFrame(pc.NextSeq(), 20, 0))
	if err != nil || rsp.Payload[0] != protocol.RESULT_BUSY {
		t.Fatalf("drive under vision owner want RESULT_BUSY, got rsp=%+v err=%v", rsp, err)
	}
	// 白名单校验：视觉主导期间调参写命令（如关闭速度闭环、改满速脉冲）同样必须被拒（RESULT_BUSY）
	rsp, err = pc.Request(protocol.ClosedLoopFrame(pc.NextSeq(), false))
	if err != nil || rsp.Payload[0] != protocol.RESULT_BUSY {
		t.Fatalf("SetClosedLoop under vision owner want RESULT_BUSY, got rsp=%+v err=%v", rsp, err)
	}
	rsp, err = pc.Request(protocol.MaxPulsesFrame(pc.NextSeq(), 1, 1))
	if err != nil || rsp.Payload[0] != protocol.RESULT_BUSY {
		t.Fatalf("SetMaxPulses under vision owner want RESULT_BUSY, got rsp=%+v err=%v", rsp, err)
	}

	// 2. 在线调参 AGENT_CMD 生效
	newKp := 72.0
	rspCh := make(chan relay.AgentRsp, 2)
	pc.SetAgentStatusHandler(func(ar relay.AgentRsp) {
		select {
		case rspCh <- ar:
		default:
		}
	})
	if err := pc.SendAgentCmd(relay.AgentCmd{Op: relay.OpSetVision, TrackMode: "cascade", YawKp: &newKp}); err != nil {
		t.Fatalf("SendAgentCmd: %v", err)
	}
	// 触发一次 Poll 消费 UDP 响应
	_, _, _ = pc.Poll(100 * time.Millisecond)
	select {
	case ar := <-rspCh:
		if !ar.OK || ar.TrackMode != "cascade" || ar.YawKp != 72 {
			t.Fatalf("unexpected AgentRsp: %+v", ar)
		}
	case <-time.After(time.Second):
		t.Fatal("timed out waiting for AgentRsp")
	}

	// 3. 急停最高优先级：抢占控制权切回 PC 并把 STOP 送到 STM32
	rsp, err = pc.Request(protocol.StopFrame(pc.NextSeq()))
	if err != nil || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("stop failed: rsp=%+v err=%v", rsp, err)
	}
	if hub.Owner() != relay.OwnerPC {
		t.Fatalf("expected STOP to preempt owner to pc, got %s", hub.Owner())
	}

	// 4. 切回 PC 后，驾驶命令应直通 STM32 返回 RESULT_OK
	rsp, err = pc.Request(protocol.DriveFrame(pc.NextSeq(), 25, 10))
	if err != nil || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("drive under pc owner failed: rsp=%+v err=%v", rsp, err)
	}
}

func (f *fakeCarPort) sentSnapshot() []protocol.Frame {
	f.mu.Lock()
	defer f.mu.Unlock()
	out := make([]protocol.Frame, len(f.sent))
	copy(out, f.sent)
	return out
}

func TestHubModeCStandaloneZeroUDPOverhead(t *testing.T) {
	car := newFakeCarPort()
	hub, err := NewHub(car, "", nil)
	if err != nil {
		t.Fatalf("NewHub Mode C: %v", err)
	}
	if hub.LocalUDPAddr() != "" {
		t.Fatalf("expected empty UDP addr in Mode C, got %q", hub.LocalUDPAddr())
	}
	if has, _ := hub.HasVideoSubscribers(); has {
		t.Fatal("Mode C should never report video subscribers")
	}
}

func TestHubStopPreemptsVisionStartupRace(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal", yawKp: 65, yawKd: 14, pitchKp: 50, pitchKd: 10}
	hub, err := NewHub(car, "127.0.0.1:0", vh)
	if err != nil {
		t.Fatalf("NewHub: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
	if err != nil {
		t.Fatalf("transport.Open udp: %v", err)
	}
	defer pc.Close()

	// 等视觉循环刚发出第 1 帧启动帧后立即急停（此时仍处于 OffboardStartupFrames 帧间 sleep 窗口内）
	deadline := time.Now().Add(500 * time.Millisecond)
	for time.Now().Before(deadline) {
		if len(car.sentSnapshot()) >= 1 {
			break
		}
		time.Sleep(2 * time.Millisecond)
	}
	if rsp, err := pc.Request(protocol.StopFrame(pc.NextSeq())); err != nil || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("STOP failed: rsp=%+v err=%v", rsp, err)
	}
	// 等待足够长的时间，确认残留的启动帧（特别是 ArmFrame）绝不会被继续下发
	time.Sleep(80 * time.Millisecond)

	frames := car.sentSnapshot()
	stopIdx := -1
	for i, f := range frames {
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_STOP {
			stopIdx = i
		}
	}
	if stopIdx < 0 {
		t.Fatal("expected CMD_SYSTEM_STOP to be sent to STM32")
	}
	if stopIdx != len(frames)-1 {
		t.Fatalf("unexpected frames sent after STOP: stopIdx=%d total=%d tail=%+v", stopIdx, len(frames), frames[stopIdx+1:])
	}
}

func TestHubMultiPeerReassemblyIsolated(t *testing.T) {
	car := newFakeCarPort()
	hub, err := NewHub(car, "127.0.0.1:0", nil)
	if err != nil {
		t.Fatalf("NewHub: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	raddr, err := net.ResolveUDPAddr("udp", hub.LocalUDPAddr())
	if err != nil {
		t.Fatalf("resolve: %v", err)
	}
	c1, err := net.DialUDP("udp", nil, raddr)
	if err != nil {
		t.Fatalf("dial c1: %v", err)
	}
	defer c1.Close()
	c2, err := net.DialUDP("udp", nil, raddr)
	if err != nil {
		t.Fatalf("dial c2: %v", err)
	}
	defer c2.Close()

	// 两个客户端使用相同的 FrameID=1 交错发送超 MTU 的多片 AGENT_CMD（用 JSON 空白填充超过 1200B）
	pad := strings.Repeat(" ", relay.DefaultMTU+100)
	p1 := []byte(`{"op":"get_state"}` + pad)
	p2 := []byte(`{"op":"unknown_peer2"}` + pad)
	chunks1, err := relay.Split(relay.ChanAgentCmd, 1, p1, relay.DefaultMTU)
	if err != nil || len(chunks1) < 2 {
		t.Fatalf("split p1: len=%d err=%v", len(chunks1), err)
	}
	chunks2, err := relay.Split(relay.ChanAgentCmd, 1, p2, relay.DefaultMTU)
	if err != nil || len(chunks2) < 2 {
		t.Fatalf("split p2: len=%d err=%v", len(chunks2), err)
	}

	// 交错发送：c1[0], c2[0], c1[1], c2[1]
	_, _ = c1.Write(chunks1[0])
	_, _ = c2.Write(chunks2[0])
	_, _ = c1.Write(chunks1[1])
	_, _ = c2.Write(chunks2[1])

	readRsp := func(conn *net.UDPConn) relay.AgentRsp {
		t.Helper()
		_ = conn.SetReadDeadline(time.Now().Add(time.Second))
		buf := make([]byte, relay.MaxPacketBytes)
		n, err := conn.Read(buf)
		if err != nil {
			t.Fatalf("read rsp: %v", err)
		}
		pkt, err := relay.DecodeChunk(buf[:n])
		if err != nil || pkt.Channel != relay.ChanAgentRsp {
			t.Fatalf("decode rsp: pkt=%+v err=%v", pkt, err)
		}
		var rsp relay.AgentRsp
		if err := json.Unmarshal(pkt.Payload, &rsp); err != nil {
			t.Fatalf("unmarshal rsp: %v", err)
		}
		return rsp
	}

	rsp1 := readRsp(c1)
	rsp2 := readRsp(c2)
	if !rsp1.OK {
		t.Fatalf("peer1 expected OK get_state, got %+v", rsp1)
	}
	if rsp2.OK || !strings.Contains(rsp2.Error, "unknown_peer2") {
		t.Fatalf("peer2 expected isolated unknown_peer2 error, got %+v", rsp2)
	}
}

func TestHubMediaEventDrivenDelivery(t *testing.T) {
	car := newFakeCarPort()
	hub, err := NewHub(car, "127.0.0.1:0", nil)
	if err != nil {
		t.Fatalf("NewHub: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
	if err != nil {
		t.Fatalf("transport.Open udp: %v", err)
	}
	defer pc.Close()

	mediaCh := make(chan relay.MediaFrame, 2)
	pc.SetMediaHandler(func(mf relay.MediaFrame) {
		select {
		case mediaCh <- mf:
		default:
		}
	})

	// 等订阅包抵达 Hub
	deadline := time.Now().Add(500 * time.Millisecond)
	for time.Now().Before(deadline) {
		if ok, _ := hub.HasVideoSubscribers(); ok {
			break
		}
		time.Sleep(5 * time.Millisecond)
	}
	if ok, _ := hub.HasVideoSubscribers(); !ok {
		t.Fatal("expected video subscriber to be registered")
	}

	wantJPEG := []byte{0xFF, 0xD8, 0x11, 0x22, 0xFF, 0xD9}
	hub.PublishMedia(relay.MediaFrame{
		Meta: relay.FrameMeta{TimestampMs: 123456, Owner: relay.OwnerPC},
		JPEG: wantJPEG,
	})

	// 触发 Poll 接收 UDP 数据并回调 onMedia
	_, _, _ = pc.Poll(100 * time.Millisecond)
	select {
	case got := <-mediaCh:
		if got.Meta.TimestampMs != 123456 || !bytes.Equal(got.JPEG, wantJPEG) {
			t.Fatalf("unexpected media frame: %+v", got)
		}
	case <-time.After(time.Second):
		t.Fatal("timed out waiting for event-driven media frame")
	}
}

type failingCarPort struct{}

func (failingCarPort) Send(protocol.Frame) error { return errors.New("serial disconnected") }
func (failingCarPort) Poll(time.Duration) (protocol.Frame, bool, error) {
	return protocol.Frame{}, false, errors.New("EIO: serial unplugged")
}
func (failingCarPort) NextSeq() uint8 { return 1 }
func (failingCarPort) Close() error   { return nil }

func TestHubExitsOnPersistentSerialError(t *testing.T) {
	hub, err := NewHub(failingCarPort{}, "", nil)
	if err != nil {
		t.Fatalf("NewHub: %v", err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
	defer cancel()
	if err := hub.Run(ctx); err == nil {
		t.Fatal("expected Hub.Run to return error on persistent serial failure")
	}
}

func TestHubSingleAxisPitchUsesGimbalFrame(t *testing.T) {
	car := newFakeCarPort()
	hub, err := NewHub(car, "", &fakeVisionHooks{})
	if err != nil {
		t.Fatalf("NewHub: %v", err)
	}
	hub.SubmitVisionCommand(follow.Command{PitchSet: true, Pitch: 72})

	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	deadline := time.Now().Add(500 * time.Millisecond)
	for time.Now().Before(deadline) {
		for _, f := range car.sentSnapshot() {
			if f.Dev == protocol.DEV_STEERING && f.Cmd == protocol.CMD_STEERING_ANGLE {
				t.Fatalf("unexpected legacy CMD_STEERING_ANGLE frame: %+v", f)
			}
			if f.Dev == protocol.DEV_STEERING && f.Cmd == protocol.CMD_STEERING_GIMBAL {
				if f.Len != 2 || f.Payload[0] != 72 || f.Payload[1] != 90 {
					t.Fatalf("CMD_STEERING_GIMBAL payload = %v (len=%d), want [72 90]", f.Payload[:f.Len], f.Len)
				}
				return
			}
		}
		time.Sleep(5 * time.Millisecond)
	}
	t.Fatalf("timed out waiting for CMD_STEERING_GIMBAL, sent=%+v", car.sentSnapshot())
}

func TestHubStreamAndDetectStartupZeroSerialAndExitSilent(t *testing.T) {
	for _, mode := range []relay.VisionMode{relay.VisionStream, relay.VisionDetect} {
		t.Run(string(mode), func(t *testing.T) {
			car := newFakeCarPort()
			vh := &fakeVisionHooks{trackMode: "gimbal"}
			hub, err := newHubWithMode(car, "127.0.0.1:0", vh, mode)
			if err != nil {
				t.Fatalf("newHubWithMode(%s): %v", mode, err)
			}
			if hub.Owner() != relay.OwnerPC || hub.VisionMode() != mode {
				t.Fatalf("got owner=%s mode=%s, want owner=pc mode=%s", hub.Owner(), hub.VisionMode(), mode)
			}
			ctx, cancel := context.WithCancel(context.Background())
			done := make(chan struct{})
			go func() {
				_ = hub.Run(ctx)
				close(done)
			}()
			time.Sleep(60 * time.Millisecond)
			cancel()
			<-done
			if got := car.sentSnapshot(); len(got) != 0 {
				t.Fatalf("%s startup/exit must send 0 serial frames, got %+v", mode, got)
			}
		})
	}
}

func TestHubTrackToStreamOrderedReleaseNoFailsafe(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal", yawKp: 65, yawKd: 14, pitchKp: 50, pitchKd: 10}
	hub, err := newHubWithMode(car, "127.0.0.1:0", vh, relay.VisionTrack)
	if err != nil {
		t.Fatalf("newHubWithMode: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
	if err != nil {
		t.Fatalf("transport.Open: %v", err)
	}
	defer pc.Close()

	rspCh := make(chan relay.AgentRsp, 4)
	pc.SetAgentStatusHandler(func(ar relay.AgentRsp) {
		select {
		case rspCh <- ar:
		default:
		}
	})

	beforeLen := len(car.sentSnapshot())
	if err := pc.SendAgentCmd(relay.AgentCmd{Op: relay.OpSetVision, VisionMode: relay.VisionStream}); err != nil {
		t.Fatalf("SendAgentCmd: %v", err)
	}
	deadline := time.Now().Add(time.Second)
	var gotRsp relay.AgentRsp
	for time.Now().Before(deadline) {
		_, _, _ = pc.Poll(20 * time.Millisecond)
		select {
		case ar := <-rspCh:
			if ar.VisionMode == relay.VisionStream {
				gotRsp = ar
				goto matched
			}
		default:
		}
	}
	t.Fatal("timed out waiting for AgentRsp vision_mode=stream")
matched:
	if !gotRsp.OK || gotRsp.Owner != relay.OwnerPC || !gotRsp.HasVision || !gotRsp.HasDetector {
		t.Fatalf("unexpected AgentRsp: %+v", gotRsp)
	}

	// 校验异步有序退权三帧：Drive(0,0) → Arm(false) → Mode(RC)，且绝不含 CMD_SYSTEM_STOP
	step := 0
	var tail []protocol.Frame
	waitRelease := time.Now().Add(500 * time.Millisecond)
	for time.Now().Before(waitRelease) {
		tail = car.sentSnapshot()[beforeLen:]
		step = 0
		for _, f := range tail {
			if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_STOP {
				t.Fatalf("active release must not send CMD_SYSTEM_STOP (would latch failsafe): %+v", tail)
			}
			switch step {
			case 0:
				if f.Dev == protocol.DEV_CHASSIS && f.Cmd == protocol.CMD_CHASSIS_DRIVE && f.Len == 2 && f.Payload[0] == 0 && f.Payload[1] == 0 {
					step = 1
				}
			case 1:
				if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_READY && f.Len == 1 && f.Payload[0] == 0 {
					step = 2
				}
			case 2:
				if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_MODE && f.Len == 1 && f.Payload[0] == byte(protocol.MODE_RC) {
					step = 3
				}
			}
		}
		if step == 3 {
			break
		}
		time.Sleep(10 * time.Millisecond)
	}
	if step != 3 {
		t.Fatalf("ordered release sequence Drive(0,0)->Arm(false)->Mode(RC) incomplete (step=%d), tail=%+v", step, tail)
	}
}

func TestHubPassiveInterruptDowngradesToDetectWithoutModeRC(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal"}
	hub, err := newHubWithMode(car, "127.0.0.1:0", vh, relay.VisionTrack)
	if err != nil {
		t.Fatalf("newHubWithMode: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	// 启动初期先持续喂健康的 Offboard+Armed 遥测，随后模拟操作员用 PS2 切入 AUTO_AVOID。
	car.rxCh <- protocol.EncodeTelemetry(protocol.Telemetry{
		Mode: protocol.MODE_OFFBOARD, Flags: protocol.FLAG_ARMED,
	}, 1)
	time.Sleep(visionStartupGrace + 50*time.Millisecond)
	if hub.Owner() != relay.OwnerVision || hub.VisionMode() != relay.VisionTrack {
		t.Fatalf("expected still tracking before PS2 switch, got owner=%s mode=%s", hub.Owner(), hub.VisionMode())
	}

	mark := len(car.sentSnapshot())
	car.rxCh <- protocol.EncodeTelemetry(protocol.Telemetry{
		Mode: protocol.MODE_AUTO_AVOID, Flags: protocol.FLAG_ARMED,
	}, 2)

	deadline := time.Now().Add(500 * time.Millisecond)
	for time.Now().Before(deadline) {
		if hub.Owner() == relay.OwnerPC && hub.VisionMode() == relay.VisionDetect {
			break
		}
		time.Sleep(10 * time.Millisecond)
	}
	if hub.Owner() != relay.OwnerPC || hub.VisionMode() != relay.VisionDetect {
		t.Fatalf("expected downgrade to owner=pc mode=detect, got owner=%s mode=%s", hub.Owner(), hub.VisionMode())
	}
	// 等待一段确认绝不复抢，且严禁发 Mode(RC) 覆盖操作员的 AUTO_AVOID
	time.Sleep(80 * time.Millisecond)
	if hub.Owner() != relay.OwnerPC || hub.VisionMode() != relay.VisionDetect {
		t.Fatalf("vision unexpectedly reclaimed control: owner=%s mode=%s", hub.Owner(), hub.VisionMode())
	}
	for _, f := range car.sentSnapshot()[mark:] {
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_MODE && f.Len == 1 && f.Payload[0] == byte(protocol.MODE_RC) {
			t.Fatalf("passive interrupt must NOT send Mode(RC), got %+v", f)
		}
	}
}

func TestHubNoDetectorRejectsDetectAndTrack(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{noDetector: true}
	hub, err := newHubWithMode(car, "127.0.0.1:0", vh, relay.VisionStream)
	if err != nil {
		t.Fatalf("newHubWithMode stream without detector: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
	if err != nil {
		t.Fatalf("transport.Open: %v", err)
	}
	defer pc.Close()

	rspCh := make(chan relay.AgentRsp, 4)
	pc.SetAgentStatusHandler(func(ar relay.AgentRsp) {
		select {
		case rspCh <- ar:
		default:
		}
	})

	waitRsp := func(cmd relay.AgentCmd) relay.AgentRsp {
		t.Helper()
		// drain stale subscribe responses first
		for len(rspCh) > 0 {
			<-rspCh
		}
		if err := pc.SendAgentCmd(cmd); err != nil {
			t.Fatalf("SendAgentCmd: %v", err)
		}
		deadline := time.Now().Add(time.Second)
		for time.Now().Before(deadline) {
			_, _, _ = pc.Poll(20 * time.Millisecond)
			select {
			case ar := <-rspCh:
				return ar
			default:
			}
		}
		t.Fatalf("timed out waiting for AgentRsp to %+v", cmd)
		return relay.AgentRsp{}
	}

	// 等首次订阅回包落袋
	_, _, _ = pc.Poll(50 * time.Millisecond)

	for _, target := range []relay.VisionMode{relay.VisionDetect, relay.VisionTrack} {
		ar := waitRsp(relay.AgentCmd{Op: relay.OpSetVision, VisionMode: target})
		if ar.OK || ar.Error == "" || ar.HasDetector || ar.VisionMode != relay.VisionStream || ar.Owner != relay.OwnerPC {
			t.Fatalf("expected reject for %s without detector, got %+v", target, ar)
		}
	}
	if ar := waitRsp(relay.AgentCmd{Op: relay.OpSetOwner, Owner: relay.OwnerVision}); ar.OK {
		t.Fatalf("expected OpSetOwner(vision) rejected without detector, got %+v", ar)
	}
	if ar := waitRsp(relay.AgentCmd{Op: relay.OpSetVision, VisionMode: relay.VisionStream}); !ar.OK || ar.VisionMode != relay.VisionStream {
		t.Fatalf("expected stream allowed without detector, got %+v", ar)
	}

	// 顺带校验 resolveVisionMode 边界
	if m, err := resolveVisionMode(true, ""); err != nil || m != relay.VisionTrack {
		t.Fatalf("legacy -vision got (%q, %v), want track", m, err)
	}
	if _, err := resolveVisionMode(true, "off"); err == nil {
		t.Fatal("expected conflict error for -vision + -vision-mode off")
	}
	if m, err := resolveVisionMode(false, "stream"); err != nil || m != relay.VisionStream {
		t.Fatalf("stream got (%q, %v)", m, err)
	}
}

func TestHubOwnerPCNoSerialSideEffects(t *testing.T) {
	runCase := func(name string, vh visionHooks, initMode relay.VisionMode, cmds []relay.AgentCmd, wantModes []relay.VisionMode) {
		t.Helper()
		t.Run(name, func(t *testing.T) {
			car := newFakeCarPort()
			hub, err := newHubWithMode(car, "127.0.0.1:0", vh, initMode)
			if err != nil {
				t.Fatalf("newHubWithMode: %v", err)
			}
			ctx, cancel := context.WithCancel(context.Background())
			done := make(chan struct{})
			go func() {
				_ = hub.Run(ctx)
				close(done)
			}()
			defer func() {
				cancel()
				<-done
			}()

			pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
			if err != nil {
				t.Fatalf("transport.Open: %v", err)
			}
			defer pc.Close()

			rspCh := make(chan relay.AgentRsp, 4)
			pc.SetAgentStatusHandler(func(ar relay.AgentRsp) {
				select {
				case rspCh <- ar:
				default:
				}
			})
			_, _, _ = pc.Poll(50 * time.Millisecond)

			for i, cmd := range cmds {
				for len(rspCh) > 0 {
					<-rspCh
				}
				if err := pc.SendAgentCmd(cmd); err != nil {
					t.Fatalf("SendAgentCmd[%d]: %v", i, err)
				}
				var got relay.AgentRsp
				deadline := time.Now().Add(time.Second)
				for time.Now().Before(deadline) {
					_, _, _ = pc.Poll(20 * time.Millisecond)
					select {
					case ar := <-rspCh:
						got = ar
						goto received
					default:
					}
				}
				t.Fatalf("cmd[%d] %+v timed out waiting for AgentRsp", i, cmd)
			received:
				if !got.OK || got.Owner != relay.OwnerPC || got.VisionMode != wantModes[i] {
					t.Fatalf("cmd[%d] %+v got %+v, want OK owner=pc mode=%s", i, cmd, got, wantModes[i])
				}
				if sent := car.sentSnapshot(); len(sent) != 0 {
					t.Fatalf("cmd[%d] %+v must not emit any serial frame in OwnerPC, got %+v", i, cmd, sent)
				}
			}
		})
	}

	// 1. 纯中继（vision==nil）：收到旧版 set_owner=pc 必须零串口副作用
	runCase(
		"pure_relay_set_owner_pc",
		nil,
		relay.VisionOff,
		[]relay.AgentCmd{{Op: relay.OpSetOwner, Owner: relay.OwnerPC}},
		[]relay.VisionMode{relay.VisionOff},
	)

	// 2. STREAM/DETECT 处于 OwnerPC：互切 stream/detect 或收到旧版 set_owner=pc 均不得误发 Drive/Arm/Mode(RC)
	runCase(
		"stream_detect_and_legacy_set_owner_pc",
		&fakeVisionHooks{trackMode: "gimbal"},
		relay.VisionStream,
		[]relay.AgentCmd{
			{Op: relay.OpSetOwner, Owner: relay.OwnerPC},
			{Op: relay.OpSetVision, VisionMode: relay.VisionDetect},
			{Op: relay.OpSetOwner, Owner: relay.OwnerPC},
			{Op: relay.OpSetVision, VisionMode: relay.VisionStream},
		},
		[]relay.VisionMode{
			relay.VisionStream,
			relay.VisionDetect,
			relay.VisionDetect,
			relay.VisionStream,
		},
	)
}

func TestHubReleaseAbortsOnImmediateTrackReentry(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal"}
	hub, err := newHubWithMode(car, "", vh, relay.VisionTrack)
	if err != nil {
		t.Fatalf("newHubWithMode: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	// 先切出 TRACK 再立刻切回 TRACK：异步退权应因 ownerGen 变化立即中止，不发 Arm(false)/Mode(RC)。
	if err := hub.SetVisionMode(relay.VisionStream); err != nil {
		t.Fatalf("SetVisionMode(stream): %v", err)
	}
	if err := hub.SetVisionMode(relay.VisionTrack); err != nil {
		t.Fatalf("SetVisionMode(track): %v", err)
	}
	time.Sleep(80 * time.Millisecond)

	for _, f := range car.sentSnapshot() {
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_READY && f.Len == 1 && f.Payload[0] == 0 {
			t.Fatalf("stale release Arm(false) fired after re-entering TRACK: %+v", f)
		}
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_MODE && f.Len == 1 && f.Payload[0] == byte(protocol.MODE_RC) {
			t.Fatalf("stale release Mode(RC) fired after re-entering TRACK: %+v", f)
		}
	}
}

func TestHubSubmitVisionCommandRejectsStaleGen(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal"}
	hub, err := newHubWithMode(car, "", vh, relay.VisionTrack)
	if err != nil {
		t.Fatalf("newHubWithMode: %v", err)
	}
	oldGen := hub.OwnerGen()

	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	// TRACK -> STREAM -> TRACK 推进 ownerGen
	if err := hub.SetVisionMode(relay.VisionStream); err != nil {
		t.Fatalf("SetVisionMode(stream): %v", err)
	}
	if err := hub.SetVisionMode(relay.VisionTrack); err != nil {
		t.Fatalf("SetVisionMode(track): %v", err)
	}
	// 用上一轮 oldGen 提交非零驱动指令，必须被丢弃
	hub.SubmitVisionCommandForGen(oldGen, follow.Command{Throttle: 80, Turn: 40})
	time.Sleep(120 * time.Millisecond)

	for _, f := range car.sentSnapshot() {
		if f.Dev == protocol.DEV_CHASSIS && f.Cmd == protocol.CMD_CHASSIS_DRIVE && f.Len == 2 {
			if int8(f.Payload[0]) == 80 || int8(f.Payload[1]) == 40 {
				t.Fatalf("stale generation vision command leaked to STM32: %+v", f)
			}
		}
	}
}

func TestHubDisarmPreemptsVisionOwnerWithoutFailsafe(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal", yawKp: 65, yawKd: 14, pitchKp: 50, pitchKd: 10}
	hub, err := newHubWithMode(car, "127.0.0.1:0", vh, relay.VisionTrack)
	if err != nil {
		t.Fatalf("newHubWithMode: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
	if err != nil {
		t.Fatalf("transport.Open: %v", err)
	}
	defer pc.Close()

	rspCh := make(chan relay.AgentRsp, 4)
	pc.SetAgentStatusHandler(func(ar relay.AgentRsp) {
		select {
		case rspCh <- ar:
		default:
		}
	})
	_, _, _ = pc.Poll(50 * time.Millisecond)
	for len(rspCh) > 0 {
		<-rspCh
	}

	// 1. 视觉接管期间 SetReady(1) 仍被拦截回 RESULT_BUSY
	rsp, err := pc.Request(protocol.ArmFrame(pc.NextSeq(), true))
	if err != nil || rsp.Payload[0] != protocol.RESULT_BUSY {
		t.Fatalf("SetReady(1) under OwnerVision want RESULT_BUSY, got rsp=%+v err=%v", rsp, err)
	}
	if hub.Owner() != relay.OwnerVision || hub.VisionMode() != relay.VisionTrack {
		t.Fatalf("SetReady(1) must not change owner/mode, got owner=%s mode=%s", hub.Owner(), hub.VisionMode())
	}

	// 2. 视觉接管期间 SetReady(0)（DISARM）必须安全抢占：原子切回 PC、降级 DETECT、先发 Drive(0,0) 再透传 SetReady(0)，绝不发 Stop
	mark := len(car.sentSnapshot())
	disarmSeq := pc.NextSeq()
	rsp, err = pc.Request(protocol.ArmFrame(disarmSeq, false))
	if err != nil || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("SetReady(0) under OwnerVision want RESULT_OK, got rsp=%+v err=%v", rsp, err)
	}
	if hub.Owner() != relay.OwnerPC || hub.VisionMode() != relay.VisionDetect {
		t.Fatalf("expected owner=pc mode=detect after DISARM, got owner=%s mode=%s", hub.Owner(), hub.VisionMode())
	}

	// 校验 AgentRsp 广播通知 PC
	deadline := time.Now().Add(time.Second)
	gotBroadcast := false
	for time.Now().Before(deadline) {
		_, _, _ = pc.Poll(20 * time.Millisecond)
		select {
		case ar := <-rspCh:
			if ar.OK && ar.Owner == relay.OwnerPC && ar.VisionMode == relay.VisionDetect {
				gotBroadcast = true
			}
		default:
		}
		if gotBroadcast {
			break
		}
	}
	if !gotBroadcast {
		t.Fatal("timed out waiting for AgentRsp broadcast after OwnerVision DISARM")
	}

	// 校验串口帧序列：Drive(0,0) 在 SetReady(0) 之前，且不含任何 STOP 帧（不锁存 Failsafe）
	tail := car.sentSnapshot()[mark:]
	driveZeroIdx, disarmIdx := -1, -1
	for i, f := range tail {
		if (f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_STOP) ||
			(f.Dev == protocol.DEV_CHASSIS && f.Cmd == protocol.CMD_CHASSIS_STOP) {
			t.Fatalf("DISARM preempt must not emit STOP (would latch failsafe): %+v", tail)
		}
		if driveZeroIdx < 0 && f.Dev == protocol.DEV_CHASSIS && f.Cmd == protocol.CMD_CHASSIS_DRIVE && f.Len == 2 && f.Payload[0] == 0 && f.Payload[1] == 0 {
			driveZeroIdx = i
		}
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_READY && f.Len == 1 && f.Payload[0] == 0 && f.Seq == disarmSeq {
			disarmIdx = i
		}
	}
	if driveZeroIdx < 0 || disarmIdx < 0 || driveZeroIdx >= disarmIdx {
		t.Fatalf("expected Drive(0,0) before SetReady(0) seq=%d, got driveZeroIdx=%d disarmIdx=%d tail=%+v", disarmSeq, driveZeroIdx, disarmIdx, tail)
	}
}

func TestHubPCWriteCancelsPendingReleaseRace(t *testing.T) {
	car := newFakeCarPort()
	vh := &fakeVisionHooks{trackMode: "gimbal"}
	hub, err := newHubWithMode(car, "127.0.0.1:0", vh, relay.VisionTrack)
	if err != nil {
		t.Fatalf("newHubWithMode: %v", err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		_ = hub.Run(ctx)
		close(done)
	}()
	defer func() {
		cancel()
		<-done
	}()

	pc, err := transport.Open("udp://"+hub.LocalUDPAddr(), 115200, time.Second)
	if err != nil {
		t.Fatalf("transport.Open: %v", err)
	}
	defer pc.Close()

	// 1. 触发主动退权（开启 30ms 异步三帧窗口），随后在 30ms 内立刻以 PC 身份发送 Offboard + Arm
	if err := hub.SetOwner(relay.OwnerPC); err != nil {
		t.Fatalf("SetOwner(pc): %v", err)
	}
	modeSeq := pc.NextSeq()
	rsp, err := pc.Request(protocol.ModeFrame(modeSeq, protocol.MODE_OFFBOARD))
	if err != nil || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("SetMode(Offboard) failed: rsp=%+v err=%v", rsp, err)
	}
	armSeq := pc.NextSeq()
	rsp, err = pc.Request(protocol.ArmFrame(armSeq, true))
	if err != nil || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("SetReady(1) failed: rsp=%+v err=%v", rsp, err)
	}

	// 2. 等待超过 30ms 退权窗口，确保迟到的旧 Arm(false)/Mode(RC) 已被 ownerGen 递增作废，绝不覆写 PC 新会话
	time.Sleep(80 * time.Millisecond)

	sent := car.sentSnapshot()
	modeIdx := -1
	for i, f := range sent {
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_MODE && f.Seq == modeSeq && f.Len == 1 && f.Payload[0] == byte(protocol.MODE_OFFBOARD) {
			modeIdx = i
			break
		}
	}
	if modeIdx < 0 {
		t.Fatalf("PC SetMode(Offboard) frame seq=%d not found in %+v", modeSeq, sent)
	}
	for _, f := range sent[modeIdx+1:] {
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_READY && f.Len == 1 && f.Payload[0] == 0 {
			t.Fatalf("stale release Arm(false) fired after PC SetMode(Offboard): %+v", sent[modeIdx:])
		}
		if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_SET_MODE && f.Len == 1 && f.Payload[0] == byte(protocol.MODE_RC) {
			t.Fatalf("stale release Mode(RC) fired after PC SetMode(Offboard): %+v", sent[modeIdx:])
		}
	}
}

func TestBuildRpicamOptionsFromVisionConfig(t *testing.T) {
	opts, err := buildRpicamOptions(visionConfig{
		Camera:       "0",
		RpicamWidth:  640,
		RpicamHeight: 480,
		RpicamFPS:    30,
		RpicamArgs:   "--ev 0.8 --metering spot",
		RotateDeg:    180,
	})
	if err != nil {
		t.Fatalf("buildRpicamOptions: %v", err)
	}
	if opts.CameraIndex != 0 || opts.Width != 640 || opts.Height != 480 || opts.FPS != 30 || opts.RotateDeg != 180 {
		t.Fatalf("unexpected opts: %+v", opts)
	}
	if len(opts.ExtraArgs) != 4 || opts.ExtraArgs[0] != "--ev" || opts.ExtraArgs[3] != "spot" {
		t.Fatalf("unexpected extra args: %#v", opts.ExtraArgs)
	}

	if _, err := buildRpicamOptions(visionConfig{Camera: "/dev/video0"}); err == nil {
		t.Fatal("expected error for non-numeric camera with rpicam backend")
	}
	if _, err := buildRpicamOptions(visionConfig{Camera: "0", RpicamArgs: "--codec mjpeg"}); err == nil {
		t.Fatal("expected error for reserved --codec in -rpicam-args")
	}
}

func TestTelemetryToSensorFeedbackAndVisionConfigOverrides(t *testing.T) {
	if visionCmdStaleTTL != 550*time.Millisecond {
		t.Fatalf("visionCmdStaleTTL = %v, want 550ms", visionCmdStaleTTL)
	}
	if fb := telemetryToSensorFeedback(nil); fb.Valid {
		t.Fatalf("nil telemetry must yield Valid=false, got %+v", fb)
	}
	tel := &protocol.Telemetry{
		DistanceMM: 480,
		IRMask:     0x01,
		Flags:      protocol.FLAG_OBSTACLE,
		Flags2:     protocol.FLAG2_STEER_ACKERMANN,
		Level:      60,
		SonarDeg:   90,
	}
	fb := telemetryToSensorFeedback(tel)
	if !fb.Valid || !fb.SonarValid || fb.SonarMM != 480 || !fb.SonarDegValid || fb.SonarDeg != 90 ||
		!fb.IRLeft || fb.IRRight || !fb.FWObstacle || !fb.HasSteerMode || !fb.SteerAckermann {
		t.Fatalf("unexpected SensorFeedback: %+v", fb)
	}

	p := follow.DefaultParams(640, 480)
	cfg := visionConfig{
		YawSign:       -1,
		PitchSign:     -1,
		MaxThrottle:   35,
		MinScore:      0.52,
		ForwardPitch:  60,
		GesturePause:  true,
		ReacquireTurn: true,
	}
	if err := applyVisionConfigToParams(&p, cfg); err != nil {
		t.Fatalf("applyVisionConfigToParams: %v", err)
	}
	if p.MaxThrottle != 35 || p.MinScore != 0.52 || p.ForwardPitch != 60 || !p.GesturePauseEnabled || !p.ReacquireTurnEnabled || p.YawSign != -1 || p.PitchSign != -1 {
		t.Fatalf("overrides not applied: %+v", p)
	}
	for _, bad := range []visionConfig{
		{MaxThrottle: 101, MinScore: -1, ForwardPitch: -1},
		{MaxThrottle: -1, MinScore: 0, ForwardPitch: -1},
		{MaxThrottle: -1, MinScore: 1.5, ForwardPitch: -1},
		{MaxThrottle: -1, MinScore: -1, ForwardPitch: 181},
	} {
		if err := validateVisionConfig(bad); err == nil {
			t.Fatalf("expected error for invalid config %+v", bad)
		}
	}
}
