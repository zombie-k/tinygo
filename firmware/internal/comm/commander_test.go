package comm

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// cfg is the shared test configuration: a 90% level ceiling and Link enabled.
func cfg() control.Config { return control.Config{MaxLevel: 90, AllowLink: true} }

// req builds a request frame with an optional payload.
func req(dev, cmd, seq uint8, payload ...byte) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, dev, cmd, seq, payload)
}

// wantResult asserts that reply i exists and carries the wanted result code,
// then returns the whole response frame for further checks.
func wantResult(t *testing.T, b Batch, i int, want uint8) protocol.Frame {
	t.Helper()
	if i >= b.ReplyN {
		t.Fatalf("reply %d missing (ReplyN=%d)", i, b.ReplyN)
	}
	r := b.Replies[i]
	if !r.Valid {
		t.Fatalf("reply %d not marked valid", i)
	}
	if got := r.Frame.Payload[0]; got != want {
		t.Fatalf("reply %d result = %d, want %d", i, got, want)
	}
	return r.Frame
}

func TestStopAlwaysAccepted(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStop, 1, nil)}, &st, cfg(), 0)
	if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] != protocol.ResultOK {
		t.Fatalf("%+v", b)
	}
	if st.Armed {
		t.Fatal("stop should disarm")
	}
}

func TestDriveOnlyInLink(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	st.Mode = control.ModeManual
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, 2, []byte{50, 10})}, &st, cfg(), 0)
	if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] == protocol.ResultOK {
		t.Fatal("drive should be rejected outside Link")
	}
}

func TestLinkArmAndDrive(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	frames := []protocol.Frame{
		protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetMode, 1, []byte{byte(control.ModeLink)}),
		protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, 2, []byte{1}),
		protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, 3, []byte{50, 10}),
	}
	b := h.HandleBatch(frames, &st, cfg(), 100)
	if st.Mode != control.ModeLink || !st.Armed || !b.Host.DriveSet || b.Host.Throttle != 50 || b.Host.Turn != 10 {
		t.Fatalf("st=%+v batch=%+v", st, b)
	}
}

// TestDriveInLinkRequiresArmed covers the Link half of the drive permission:
// entering Link alone leaves the car disarmed and drive must be refused.
func TestDriveInLinkRequiresArmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevChassis, protocol.CmdChassisDrive, 2, 50, 10),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultNotArmed)
	if st.Mode != control.ModeLink || st.Armed {
		t.Fatalf("mode=%v armed=%v", st.Mode, st.Armed)
	}
	if b.Host.DriveSet {
		t.Fatal("rejected drive must not set Host.DriveSet")
	}
}

// TestWheelPermissionsAndValues walks the three drive-permission cases for
// SetWheel and checks that wheel values are parsed as signed bytes.
func TestWheelPermissionsAndValues(t *testing.T) {
	// Outside Link drive is unsupported, even when armed.
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevChassis, protocol.CmdChassisWheel, 1, 30, 40)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if b.Host.WheelSet {
		t.Fatal("rejected wheel must not set Host.WheelSet")
	}

	// In Link but disarmed: not armed.
	st = control.NewState(cfg())
	h := NewHandler()
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevChassis, protocol.CmdChassisWheel, 2, 30, 40),
	}, &st, cfg(), 0)
	wantResult(t, b, 1, protocol.ResultNotArmed)
	if b.Host.WheelSet {
		t.Fatal("disarmed wheel must not set Host.WheelSet")
	}

	// Link + armed: accepted; 0xE2 is -30 as an int8.
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 3, 1),
		req(protocol.DevChassis, protocol.CmdChassisWheel, 4, 30, 0xE2),
	}, &st, cfg(), 10)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if !b.Host.WheelSet || b.Host.Left != 30 || b.Host.Right != -30 {
		t.Fatalf("wheel host = %+v", b.Host)
	}
	if b.Host.DriveSet {
		t.Fatal("wheel must not set Host.DriveSet")
	}
}

// TestChassisStopAlwaysAcceptedAndDisarms treats the chassis-level stop as the
// same emergency stop as System.Stop: always accepted and latching disarm.
func TestChassisStopAlwaysAcceptedAndDisarms(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevChassis, protocol.CmdChassisStop, 1)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.Armed {
		t.Fatal("chassis stop should disarm")
	}
}

func TestSetReadyOutsideLinkRejected(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetReady, 1, 1)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultNotArmed)
	if st.Armed {
		t.Fatal("SetReady outside Link must not arm")
	}
}

// TestSetReadyClearsLinkLost checks that arming in Link clears the latched
// LinkLost failsafe and refreshes the link-liveness timestamp.
func TestSetReadyClearsLinkLost(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink))}, &st, cfg(), 0)

	// Simulate a latched link timeout: UpdateSafety leaves Link in this shape.
	st.Armed = false
	st.Failsafe = true
	st.Reason = control.FailsafeLinkLost

	b := h.HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1)}, &st, cfg(), 500)
	wantResult(t, b, 0, protocol.ResultOK)
	if !st.Armed || st.Failsafe || st.Reason != control.FailsafeNone {
		t.Fatalf("armed=%v failsafe=%v reason=%v", st.Armed, st.Failsafe, st.Reason)
	}
	if b.Host.LastDriveMs != 500 {
		t.Fatalf("LastDriveMs = %d, want 500", b.Host.LastDriveMs)
	}
}

func TestSetReadyFalseDisarms(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetReady, 1, 0)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.Armed {
		t.Fatal("SetReady(false) should disarm")
	}
}

func TestPIDTuningWhileArmedRejected(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	st.PID = control.NewPID(1, 2, 3, 100)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 1, 0x03, 0xE8, 0, 2, 0, 3),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBusy)
	if st.PID.Kp != 1 || st.PID.Ki != 2 || st.PID.Kd != 3 {
		t.Fatalf("PID changed while armed: %+v", st.PID)
	}
	if b.ActionN != 0 {
		t.Fatalf("rejected PID emitted %d actions", b.ActionN)
	}
}

func TestPIDTuningWhileDisarmed(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 1, 0x03, 0xE8, 0, 2, 0, 3),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.PID.Kp != 1000 || st.PID.Ki != 2 || st.PID.Kd != 3 {
		t.Fatalf("PID = %+v", st.PID)
	}
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionSetPID, A: 1000, B: 2, C: 3}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

func TestLevelClampAndAction(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 1, 200),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.Level != cfg().MaxLevel {
		t.Fatalf("level = %d, want %d", st.Level, cfg().MaxLevel)
	}
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionSetLevel, A: int32(cfg().MaxLevel)}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestActuatorTuningWhileArmedRejected covers every PermTune command that is
// not already covered above: steering, sonar servo, and IMU yaw reset.
func TestActuatorTuningWhileArmedRejected(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 1, 90),
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 2, 0x05, 0xDC),
		req(protocol.DevSteering, protocol.CmdSteeringCenter, 3),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 4, 45),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBusy)
	}
	if b.ActionN != 0 {
		t.Fatalf("rejected tuning emitted %d actions", b.ActionN)
	}

	// A shorter second batch exercises IMU.ResetYaw separately.
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevIMU, protocol.CmdIMUResetYaw, 5),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBusy)
	if b.ActionN != 0 {
		t.Fatalf("rejected yaw reset emitted %d actions", b.ActionN)
	}
}

func TestActuatorActionsWhileDisarmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 1, 45),
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 2, 0x05, 0xDC),
		req(protocol.DevSteering, protocol.CmdSteeringCenter, 3),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 4, 60),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	want := []Action{
		{Kind: ActionSteeringAngle, A: 45},
		{Kind: ActionSteeringPulse, A: 1_500_000}, // 1500 us on the wire, ns in the action
		{Kind: ActionSteeringCenter},
		{Kind: ActionSonarAngle, A: 60},
	}
	if b.ActionN != len(want) {
		t.Fatalf("ActionN = %d, want %d", b.ActionN, len(want))
	}
	for i := range want {
		if b.Actions[i] != want[i] {
			t.Fatalf("action %d = %+v, want %+v", i, b.Actions[i], want[i])
		}
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevIMU, protocol.CmdIMUResetYaw, 5),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionResetYaw}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestReadCommandsAlwaysAccepted covers the read/status commands that the
// permission table always allows.
func TestReadCommandsAlwaysAccepted(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSonar, protocol.CmdSonarRead, 1),
		req(protocol.DevTracker, protocol.CmdTrackerRead, 2),
		req(protocol.DevIMU, protocol.CmdIMUReadYaw, 3),
		req(protocol.DevSystem, protocol.CmdSystemPing, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if b.ActionN != 0 {
		t.Fatalf("reads emitted %d actions", b.ActionN)
	}
}

// TestTuningAllowedInLinkWhileArmed is the Link exception: an armed Link car
// accepts PID, level, steering, sonar, and IMU tuning from the host.
func TestTuningAllowedInLinkWhileArmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 3, 0, 1, 0, 2, 0, 3),
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 4, 50),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if !st.Armed || st.Mode != control.ModeLink {
		t.Fatalf("mode=%v armed=%v", st.Mode, st.Armed)
	}
	if st.PID.Kp != 1 || st.PID.Ki != 2 || st.PID.Kd != 3 || st.Level != 50 {
		t.Fatalf("PID=%+v level=%d", st.PID, st.Level)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 5, 45),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 6, 80),
		req(protocol.DevIMU, protocol.CmdIMUResetYaw, 7),
	}, &st, cfg(), 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if b.ActionN != 3 ||
		b.Actions[0].Kind != ActionSteeringAngle ||
		b.Actions[1].Kind != ActionSonarAngle ||
		b.Actions[2].Kind != ActionResetYaw {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestSetModeExitsLinkAndDisarms: in Link a mode switch is accepted even while
// armed, and always leaves the car disarmed in the new mode.
func TestSetModeExitsLinkAndDisarms(t *testing.T) {
	for _, mode := range []control.Mode{control.ModeManual, control.ModeTracker, control.ModeAuto} {
		c := cfg()
		c.AllowAuto = true
		st := control.NewState(c)
		h := NewHandler()
		h.HandleBatch([]protocol.Frame{
			req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
			req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		}, &st, c, 0)
		if st.Mode != control.ModeLink || !st.Armed {
			t.Fatalf("setup failed: mode=%v armed=%v", st.Mode, st.Armed)
		}
		b := h.HandleBatch([]protocol.Frame{
			req(protocol.DevSystem, protocol.CmdSystemSetMode, 3, byte(mode)),
		}, &st, c, 0)
		wantResult(t, b, 0, protocol.ResultOK)
		if st.Mode != mode || st.Armed {
			t.Fatalf("mode %v: got mode=%v armed=%v", mode, st.Mode, st.Armed)
		}
	}
}

// TestSetModeRequiresDisarmOutsideLink: outside Link an armed car cannot be
// switched (the switch would bypass the operator's arm intent).
func TestSetModeRequiresDisarmOutsideLink(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeTracker)),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBusy)
	if st.Mode != control.ModeManual {
		t.Fatalf("mode changed while armed: %v", st.Mode)
	}
}

func TestSetModeUnsupportedByConfig(t *testing.T) {
	c := cfg()
	c.AllowLink = false
	st := control.NewState(c)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if st.Mode != control.ModeManual {
		t.Fatalf("mode = %v, want Manual", st.Mode)
	}
}

func TestSetModeAutoUnsupported(t *testing.T) {
	st := control.NewState(cfg()) // AllowAuto is false
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeAuto)),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if st.Mode != control.ModeManual {
		t.Fatalf("mode = %v, want Manual", st.Mode)
	}
}

func TestUnknownCommands(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(0x7E, 0x01, 1),
		req(protocol.DevSystem, 0x77, 2),
		req(protocol.DevChassis, 0x77, 3),
		req(protocol.DevSteering, 0x77, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultUnknownCmd)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSonar, 0x77, 5),
		req(protocol.DevTracker, 0x02, 6),
		req(protocol.DevIMU, 0x77, 7),
		req(protocol.DevSystem, protocol.CmdSystemReset, 8),
	}, &st, cfg(), 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultUnknownCmd)
	}
	wantResult(t, b, 3, protocol.ResultUnsupported)
	if b.ActionN != 0 {
		t.Fatalf("unknown commands emitted %d actions", b.ActionN)
	}
}

func TestBadPayloadLengthsAndValues(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()

	// Insufficient payload lengths.
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 1, 1),
		req(protocol.DevChassis, protocol.CmdChassisWheel, 2),
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 3, 0, 1, 0, 2, 0),
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBadParam)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 5),
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 6),
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 7),
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 8, 1),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBadParam)
	}

	// Out-of-range parameter values.
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 9, 4),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 10, 2),
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 11, 181),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 12, 181),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBadParam)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 13, 2),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBadParam)
}

func TestStatusReply(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 3, 30),
	}, &st, cfg(), 0)

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemStatus, 9),
	}, &st, cfg(), 10)
	f := wantResult(t, b, 0, protocol.ResultOK)
	if f.Type != protocol.TypeRsp || f.Dev != protocol.DevSystem || f.Cmd != protocol.CmdSystemStatus || f.Seq != 9 {
		t.Fatalf("reply header = %+v", f)
	}
	if f.Len != 5 {
		t.Fatalf("status Len = %d, want 5", f.Len)
	}
	want := [4]byte{byte(control.ModeLink), 1, 30, 1<<0 | 1<<6}
	for i := range want {
		if f.Payload[1+i] != want[i] {
			t.Fatalf("status byte %d = 0x%02X, want 0x%02X", i+1, f.Payload[1+i], want[i])
		}
	}
}

func TestReplyEchoesRequest(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 0x5A),
	}, &st, cfg(), 0)
	f := wantResult(t, b, 0, protocol.ResultOK)
	if f.Type != protocol.TypeRsp || f.Dev != protocol.DevSystem || f.Cmd != protocol.CmdSystemPing || f.Seq != 0x5A {
		t.Fatalf("reply = %+v", f)
	}
	if f.Len != 1 {
		t.Fatalf("ping reply Len = %d, want 1", f.Len)
	}
}

func TestSetTelemetry(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 1, 0),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.TelemetryEnabled {
		t.Fatal("telemetry not disabled")
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 2, 1),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if !st.TelemetryEnabled {
		t.Fatal("telemetry not enabled")
	}
}

// TestLatchedDriveReplaysAcrossBatches is the core Link contract: after an
// accepted Drive the handler replays the command into every batch while the
// car stays armed in Link, so a 20Hz host drives continuously instead of
// producing 10ms pulses separated by 40ms stops. Batch.Host.LastDriveMs still
// reflects only the latest accepted drive frame, never a replay tick, and a
// newer accepted Wheel command replaces the latched Drive.
func TestLatchedDriveReplaysAcrossBatches(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 100)
	if b.Host.LastDriveMs != 100 {
		t.Fatalf("after SetReady LastDriveMs = %d, want 100", b.Host.LastDriveMs)
	}
	if b.Host.DriveSet || b.Host.WheelSet {
		t.Fatalf("no drive is latched yet: %+v", b.Host)
	}

	// 0xEC is -20 as an int8.
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 40, 0xEC),
	}, &st, cfg(), 300)
	if !b.Host.DriveSet || b.Host.Throttle != 40 || b.Host.Turn != -20 || b.Host.LastDriveMs != 300 {
		t.Fatalf("drive batch host = %+v", b.Host)
	}

	// An empty batch still replays the latched command; the timestamp is the
	// last accepted drive, not the replay time.
	b = h.HandleBatch(nil, &st, cfg(), 700)
	if !b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 40 || b.Host.Turn != -20 {
		t.Fatalf("empty batch did not replay drive: %+v", b.Host)
	}
	if b.Host.LastDriveMs != 300 {
		t.Fatalf("empty batch LastDriveMs = %d, want 300", b.Host.LastDriveMs)
	}

	// 0xE2 is -30 as an int8. A Wheel command replaces the latched Drive.
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisWheel, 4, 30, 0xE2),
	}, &st, cfg(), 900)
	if !b.Host.WheelSet || b.Host.DriveSet || b.Host.Left != 30 || b.Host.Right != -30 {
		t.Fatalf("wheel batch host = %+v", b.Host)
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 5),
	}, &st, cfg(), 1000)
	if !b.Host.WheelSet || b.Host.DriveSet || b.Host.Left != 30 || b.Host.Right != -30 {
		t.Fatalf("empty batch did not replay wheel: %+v", b.Host)
	}
	if b.Host.LastDriveMs != 900 {
		t.Fatalf("replay LastDriveMs = %d, want 900", b.Host.LastDriveMs)
	}
}

// TestStopClearsLatchedDrive checks both stop commands drop the latch (and the
// same-batch host drive), so a follow-up empty batch produces no motion while
// LastDriveMs keeps its original value for the safety grace clock.
func TestStopClearsLatchedDrive(t *testing.T) {
	cases := []struct {
		name string
		stop protocol.Frame
	}{
		{"SystemStop", req(protocol.DevSystem, protocol.CmdSystemStop, 3)},
		{"ChassisStop", req(protocol.DevChassis, protocol.CmdChassisStop, 3)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevChassis, protocol.CmdChassisDrive, 1, 50, 10),
			}, &st, cfg(), 100)

			b := h.HandleBatch([]protocol.Frame{tc.stop}, &st, cfg(), 200)
			wantResult(t, b, 0, protocol.ResultOK)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("stop leaked a drive: %+v", b.Host)
			}
			if st.Armed {
				t.Fatal("stop should disarm")
			}

			b = h.HandleBatch(nil, &st, cfg(), 300)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("latched drive survived stop: %+v", b.Host)
			}
			if b.Host.LastDriveMs != 100 {
				t.Fatalf("LastDriveMs = %d, want 100", b.Host.LastDriveMs)
			}
		})
	}
}

// TestDisarmAndModeChangeClearLatchedDrive covers the other clearing paths:
// SetReady(false), SetMode (leaving or re-entering Link), and a disarm/exit
// performed outside comm (the Link timeout in control.UpdateSafety).
func TestDisarmAndModeChangeClearLatchedDrive(t *testing.T) {
	cases := []struct {
		name   string
		change protocol.Frame
	}{
		{"SetReadyFalse", req(protocol.DevSystem, protocol.CmdSystemSetReady, 4, 0)},
		{"SetModeManual", req(protocol.DevSystem, protocol.CmdSystemSetMode, 5, byte(control.ModeManual))},
		{"SetModeLink", req(protocol.DevSystem, protocol.CmdSystemSetMode, 6, byte(control.ModeLink))},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 60, 20),
			}, &st, cfg(), 100)

			b := h.HandleBatch([]protocol.Frame{tc.change}, &st, cfg(), 200)
			wantResult(t, b, 0, protocol.ResultOK)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("transition leaked a drive: %+v", b.Host)
			}

			b = h.HandleBatch(nil, &st, cfg(), 300)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("latched drive survived transition: %+v", b.Host)
			}
		})
	}

	// Link timeout: control.UpdateSafety flips the state to disarmed Manual
	// between calls; the handler observes it on the next batch.
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 0)
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 60, 20),
	}, &st, cfg(), 100)
	st.Armed = false
	st.Mode = control.ModeManual
	b := h.HandleBatch(nil, &st, cfg(), 700)
	if b.Host.DriveSet || b.Host.WheelSet {
		t.Fatalf("latched drive survived Link timeout: %+v", b.Host)
	}
}

// TestStopClearsEarlierActions is the safety-ordering regression: the
// application runs ApplyDrive (which centres the servos when disarmed) before
// ApplyAction, so an action queued before Stop in the same batch must be
// discarded or it would move the servo after the safety centre (and, on
// AkeMan, re-latch a persistent override).
func TestStopClearsEarlierActions(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 1, 45),
		req(protocol.DevSystem, protocol.CmdSystemStop, 2),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.ActionN != 0 {
		t.Fatalf("action survived stop in the same batch: %+v", b.Actions[:b.ActionN])
	}
}

// TestActionAfterStopSurvives keeps disarmed tuning working: a servo command
// that arrives after the stop is legal and must be executed.
func TestActionAfterStopSurvives(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemStop, 1),
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 2, 45),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionSteeringAngle, A: 45}) {
		t.Fatalf("post-stop action missing: %+v", b.Actions[:b.ActionN])
	}
}

// TestModeAndArmTransitionsClearEarlierActions covers the remaining
// clearActions call sites: SetReady(false), leaving Link via SetMode, and an
// orderly SetReady(true) while disarmed in Link.
func TestModeAndArmTransitionsClearEarlierActions(t *testing.T) {
	cases := []struct {
		name   string
		frames []protocol.Frame
	}{
		{
			"SetReadyFalse",
			[]protocol.Frame{
				req(protocol.DevSteering, protocol.CmdSteeringAngle, 3, 45),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 4, 0),
			},
		},
		{
			"SetModeManual",
			[]protocol.Frame{
				req(protocol.DevSteering, protocol.CmdSteeringAngle, 3, 45),
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 4, byte(control.ModeManual)),
			},
		},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			b := h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)
			for i := 0; i < b.ReplyN; i++ {
				wantResult(t, b, i, protocol.ResultOK)
			}
			b = h.HandleBatch(tc.frames, &st, cfg(), 100)
			wantResult(t, b, 0, protocol.ResultOK)
			wantResult(t, b, 1, protocol.ResultOK)
			if b.ActionN != 0 {
				t.Fatalf("action survived transition: %+v", b.Actions[:b.ActionN])
			}
		})
	}

	// SetReady(true) is only valid while disarmed in Link; an actuator action
	// accepted in that state must not execute after the batch arms the car.
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
	}, &st, cfg(), 0)
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 2, 45),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 3, 1),
	}, &st, cfg(), 100)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.ActionN != 0 {
		t.Fatalf("action survived arm: %+v", b.Actions[:b.ActionN])
	}
}

// TestStopClearsEarlierDriveInSameBatch is the stale-drive regression: a batch
// that drives, stops, and re-arms must end with no drive in Batch.Host, and a
// later batch with no drive command must not move the car.
func TestStopClearsEarlierDriveInSameBatch(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 0)

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 60, 20),
		req(protocol.DevSystem, protocol.CmdSystemStop, 4),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 5, 1),
	}, &st, cfg(), 100)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if !st.Armed || st.Mode != control.ModeLink {
		t.Fatalf("re-arm failed: mode=%v armed=%v", st.Mode, st.Armed)
	}
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
		t.Fatalf("stale drive survived stop: %+v", b.Host)
	}

	// A follow-up batch without a drive command must yield no drive while the
	// persisted link timestamp still keeps the connection alive.
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 6),
	}, &st, cfg(), 200)
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 {
		t.Fatalf("idle batch yielded drive: %+v", b.Host)
	}
	if b.Host.LastDriveMs != 100 {
		t.Fatalf("LastDriveMs = %d, want 100", b.Host.LastDriveMs)
	}
}

// TestChassisStopClearsEarlierWheelInSameBatch covers the Chassis.Stop call
// site and the wheel half of the stale-drive clearing.
func TestChassisStopClearsEarlierWheelInSameBatch(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 0)

	// 0xD8 is -40 as an int8.
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisWheel, 3, 40, 0xD8),
		req(protocol.DevChassis, protocol.CmdChassisStop, 4),
	}, &st, cfg(), 100)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
		t.Fatalf("stale wheel survived stop: %+v", b.Host)
	}
	if st.Armed {
		t.Fatal("chassis stop should disarm")
	}
}

// TestModeAndArmTransitionsClearEarlierDriveInSameBatch checks the remaining
// clearing call sites: leaving Link via SetMode, re-entering Link via SetMode,
// and an orderly SetReady(false) disarm all discard a drive accepted earlier in
// the same batch.
func TestModeAndArmTransitionsClearEarlierDriveInSameBatch(t *testing.T) {
	cases := []struct {
		name   string
		change protocol.Frame
	}{
		{"SetModeManual", req(protocol.DevSystem, protocol.CmdSystemSetMode, 4, byte(control.ModeManual))},
		{"SetModeLink", req(protocol.DevSystem, protocol.CmdSystemSetMode, 4, byte(control.ModeLink))},
		{"SetReadyFalse", req(protocol.DevSystem, protocol.CmdSystemSetReady, 4, 0)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)

			// 0xF1 is -15 as an int8.
			b := h.HandleBatch([]protocol.Frame{
				req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 70, 0xF1),
				tc.change,
			}, &st, cfg(), 100)
			wantResult(t, b, 0, protocol.ResultOK)
			wantResult(t, b, 1, protocol.ResultOK)
			if st.Armed {
				t.Fatal("transition should disarm")
			}
			if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
				t.Fatalf("stale drive survived transition: %+v", b.Host)
			}
		})
	}
}

func TestBatchCapsAtFourFrames(t *testing.T) {
	st := control.NewState(cfg())
	frames := []protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 1),
		req(protocol.DevSystem, protocol.CmdSystemPing, 2),
		req(protocol.DevSystem, protocol.CmdSystemPing, 3),
		req(protocol.DevSystem, protocol.CmdSystemPing, 4),
		req(protocol.DevSystem, protocol.CmdSystemPing, 5),
	}
	b := NewHandler().HandleBatch(frames, &st, cfg(), 0)
	if b.ReplyN != 4 {
		t.Fatalf("ReplyN = %d, want 4", b.ReplyN)
	}
	for i := 0; i < 4; i++ {
		if got := b.Replies[i].Frame.Seq; got != uint8(i+1) {
			t.Fatalf("reply %d Seq = %d", i, got)
		}
	}
}

func TestIgnoresNonRequestFrames(t *testing.T) {
	st := control.NewState(cfg())
	f := protocol.NewFrame(protocol.TypeEvt, protocol.DevSystem, protocol.CmdEvtTelemetry, 1, make([]byte, 16))
	b := NewHandler().HandleBatch([]protocol.Frame{f}, &st, cfg(), 0)
	if b.ReplyN != 0 || b.ActionN != 0 {
		t.Fatalf("non-request produced replies=%d actions=%d", b.ReplyN, b.ActionN)
	}
}

// TestHandleBatchDoesNotAllocate enforces the no-allocation contract on the
// hot path.
func TestHandleBatchDoesNotAllocate(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	c := cfg()
	frames := []protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 50, 10),
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 4, 0, 1, 0, 2, 0, 3),
	}
	if n := testing.AllocsPerRun(100, func() {
		b := h.HandleBatch(frames, &st, c, 100)
		_ = b
	}); n != 0 {
		t.Fatalf("HandleBatch allocated %v times per run", n)
	}
}
