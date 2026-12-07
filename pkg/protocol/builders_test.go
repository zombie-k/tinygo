package protocol

import "testing"

func TestOffboardStartupFrames(t *testing.T) {
	n := byte(0)
	next := func() uint8 {
		n++
		return n
	}
	frames := OffboardStartupFrames(next)
	if len(frames) != 3 {
		t.Fatalf("len %d", len(frames))
	}
	if frames[0].Dev != DEV_SYSTEM || frames[0].Cmd != CMD_SYSTEM_SET_MODE || frames[0].Payload[0] != byte(MODE_OFFBOARD) {
		t.Fatalf("mode %+v", frames[0])
	}
	if frames[1].Dev != DEV_SYSTEM || frames[1].Cmd != CMD_SYSTEM_SET_READY || frames[1].Payload[0] != 1 {
		t.Fatalf("arm %+v", frames[1])
	}
	if frames[2].Dev != DEV_CHASSIS || frames[2].Cmd != CMD_CHASSIS_DRIVE || frames[2].Payload[0] != 0 || frames[2].Payload[1] != 0 {
		t.Fatalf("drive %+v", frames[2])
	}
}

func TestOffboardStopFrames(t *testing.T) {
	n := byte(0)
	next := func() uint8 {
		n++
		return n
	}
	frames := OffboardStopFrames(next)
	if len(frames) != 4 {
		t.Fatalf("len %d", len(frames))
	}
	if frames[0].Cmd != CMD_CHASSIS_DRIVE || frames[0].Payload[0] != 0 || frames[0].Payload[1] != 0 {
		t.Fatalf("drive %+v", frames[0])
	}
	if frames[1].Dev != DEV_SYSTEM || frames[1].Cmd != CMD_SYSTEM_STOP || frames[1].Len != 0 {
		t.Fatalf("stop %+v", frames[1])
	}
	if frames[2].Cmd != CMD_SYSTEM_SET_READY || frames[2].Payload[0] != 0 {
		t.Fatalf("disarm %+v", frames[2])
	}
	if frames[3].Cmd != CMD_SYSTEM_SET_MODE || frames[3].Payload[0] != byte(MODE_RC) {
		t.Fatalf("rc %+v", frames[3])
	}
}

func TestPitchAndGimbalFrames(t *testing.T) {
	pf := PitchFrame(4, 77)
	if pf.Dev != DEV_STEERING || pf.Cmd != CMD_STEERING_ANGLE || pf.Len != 1 || pf.Payload[0] != 77 || pf.Seq != 4 {
		t.Fatalf("pitch frame %+v", pf)
	}
	clamped := PitchFrame(1, 200)
	if clamped.Payload[0] != 180 {
		t.Fatalf("clamped pitch = %d, want 180", clamped.Payload[0])
	}
	gf := GimbalFrame(7, 82, 118)
	if gf.Dev != DEV_STEERING || gf.Cmd != CMD_STEERING_GIMBAL || gf.Len != 2 ||
		gf.Payload[0] != 82 || gf.Payload[1] != 118 || gf.Seq != 7 {
		t.Fatalf("gimbal frame %+v", gf)
	}
}

func TestTelemetryOffboardHealthy(t *testing.T) {
	ok := Telemetry{Mode: MODE_OFFBOARD, Flags: FLAG_ARMED}
	if !ok.OffboardHealthy() {
		t.Fatal("armed offboard should be healthy")
	}
	if (Telemetry{Mode: MODE_RC, Flags: FLAG_ARMED}).OffboardHealthy() {
		t.Fatal("RC must not be offboard healthy")
	}
	if (Telemetry{Mode: MODE_OFFBOARD, Flags: 0}).OffboardHealthy() {
		t.Fatal("disarmed must not be offboard healthy")
	}
	if (Telemetry{Mode: MODE_OFFBOARD, Flags: FLAG_ARMED | FLAG_FAILSAFE}).OffboardHealthy() {
		t.Fatal("failsafe must not be offboard healthy")
	}
}

func TestDecodeStatus(t *testing.T) {
	rsp := NewFrame(TYPE_RSP, DEV_SYSTEM, CMD_SYSTEM_STATUS, 3, []byte{RESULT_OK, byte(MODE_OFFBOARD), 1, 50, FLAG_ARMED})
	st, ok := DecodeStatus(rsp)
	if !ok || st.Mode != MODE_OFFBOARD || st.Armed != 1 || st.Level != 50 || st.Flags != FLAG_ARMED {
		t.Fatalf("DecodeStatus = (%+v, %v)", st, ok)
	}
}
