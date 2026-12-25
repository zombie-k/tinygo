package comm

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func testCfg(caps control.Caps) control.Config {
	return control.Config{
		DefaultMode:  control.MODE_RC,
		Caps:         caps,
		DefaultSteer: control.STEER_ACKERMANN,
		MaxLevel:     90,
		SteerServo:   control.ServoConfig{MinPulseUs: 1167, MidPulseUs: 1500, MaxPulseUs: 1833},
		SonarServo:   control.ServoConfig{TrimUs: 50},
		Speed:        control.SpeedConfig{Enabled: true, MaxPulsesL: 400, MaxPulsesR: 400},
	}
}

func TestProtocolV2ManeuversAndCapsGating(t *testing.T) {
	const fullCaps = control.CAP_STEER_SERVO | control.CAP_GIMBAL | control.CAP_IMU |
		control.CAP_ENCODERS | control.CAP_LINE | control.CAP_IR |
		control.CAP_SONAR_SERVO | control.CAP_AUTO_AVOID | control.CAP_OFFBOARD
	cfg := testCfg(fullCaps)
	st := control.NewStateWithCaps(&cfg, fullCaps)
	st.IMUOK = true
	h := NewHandler()

	// 进入 Offboard 并武装
	b := h.HandleBatch([]protocol.Frame{
		protocol.ModeFrame(1, protocol.MODE_OFFBOARD),
		protocol.ArmFrame(2, true),
	}, &st, &cfg, fullCaps, 100)
	if b.ReplyN != 2 || !st.Armed || st.Mode != control.MODE_OFFBOARD {
		t.Fatalf("offboard setup failed: replyN=%d armed=%v mode=%v", b.ReplyN, st.Armed, st.Mode)
	}

	// 下发 TURN_ANGLE(+90°, 45%, 3000ms)
	b = h.HandleBatch([]protocol.Frame{
		protocol.TurnAngleFrame(3, 9000, 45, 3000),
	}, &st, &cfg, fullCaps, 110)
	if b.ReplyN != 1 || protocol.Result(b.Replies[0].Frame.Payload[0]) != protocol.RESULT_OK {
		t.Fatalf("TurnAngle reply = %v", b.Replies[0].Frame.Payload[0])
	}
	if b.Host.Maneuver.Kind != control.MANEUVER_KIND_TURN_ANGLE || b.Host.Maneuver.DeltaCentiDeg != 9000 {
		t.Fatalf("TurnAngle req mismatch: %+v", b.Host.Maneuver)
	}

	// 下发 DRIVE_DIST(+1200, 50%, holdHeading=true, 4000ms)
	b = h.HandleBatch([]protocol.Frame{
		protocol.DriveDistFrame(4, 1200, 50, true, 4000),
	}, &st, &cfg, fullCaps, 120)
	if b.ReplyN != 1 || protocol.Result(b.Replies[0].Frame.Payload[0]) != protocol.RESULT_OK {
		t.Fatalf("DriveDist reply = %v", b.Replies[0].Frame.Payload[0])
	}
	if b.Host.Maneuver.Kind != control.MANEUVER_KIND_DRIVE_DIST || b.Host.Maneuver.DistPulses != 1200 || !b.Host.Maneuver.HoldHeading {
		t.Fatalf("DriveDist req mismatch: %+v", b.Host.Maneuver)
	}

	// arcade（无 CAP_STEER_SERVO）收到转向角度命令返回 RESULT_UNSUPPORTED
	const arcadeCaps = fullCaps &^ control.CAP_STEER_SERVO
	steerFrm, _ := protocol.ServoAngleFrame(5, 0, 120)
	b = h.HandleBatch([]protocol.Frame{steerFrm}, &st, &cfg, arcadeCaps, 130)
	if protocol.Result(b.Replies[0].Frame.Payload[0]) != protocol.RESULT_UNSUPPORTED {
		t.Fatalf("arcade steer cmd = %v, want RESULT_UNSUPPORTED", protocol.Result(b.Replies[0].Frame.Payload[0]))
	}

	// Status 响应符合 Protocol v2 7B 格式并携带 FLAG_CLOSED_LOOP
	b = h.HandleBatch([]protocol.Frame{protocol.StatusFrame(6)}, &st, &cfg, fullCaps, 140)
	s, ok := protocol.DecodeStatus(b.Replies[0].Frame)
	if !ok || s.Caps != fullCaps || s.Flags&protocol.FLAG_CLOSED_LOOP == 0 {
		t.Fatalf("DecodeStatus failed: ok=%v status=%+v", ok, s)
	}
}

func TestCommHotPathZeroAllocs(t *testing.T) {
	const fullCaps = control.CAP_STEER_SERVO | control.CAP_GIMBAL | control.CAP_IMU |
		control.CAP_ENCODERS | control.CAP_LINE | control.CAP_IR |
		control.CAP_SONAR_SERVO | control.CAP_AUTO_AVOID | control.CAP_OFFBOARD
	cfg := testCfg(fullCaps)
	st := control.NewStateWithCaps(&cfg, fullCaps)
	st.IMUOK = true
	control.SetMode(&st, &cfg, control.MODE_OFFBOARD, 0)
	control.Arm(&st)

	h := NewHandler()
	var dst Batch
	frames := [MAX_BATCH]protocol.Frame{
		protocol.DriveFrame(1, 40, -10),
		protocol.GimbalFrame(2, 75, 90),
		protocol.StatusFrame(3),
	}
	var now uint32 = 100
	allocs := testing.AllocsPerRun(200, func() {
		now += 10
		h.HandleBatchWithStopInto(&dst, frames[:3], protocol.Frame{}, false, &st, &cfg, fullCaps, now)
	})
	if allocs != 0 {
		t.Fatalf("HandleBatchWithStopInto allocs = %v, want 0", allocs)
	}
}
