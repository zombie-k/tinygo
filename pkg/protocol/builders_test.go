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

func TestSteerAngleAndGimbalFrames(t *testing.T) {
	sf, err := ServoAngleFrame(4, 0, 77)
	if err != nil {
		t.Fatal(err)
	}
	if sf.Dev != DEV_STEERING || sf.Cmd != CMD_STEERING_ANGLE || sf.Len != 1 || sf.Payload[0] != 77 || sf.Seq != 4 {
		t.Fatalf("ch0 steer frame %+v", sf)
	}
	gf := GimbalFrame(7, 82, 118)
	if gf.Dev != DEV_STEERING || gf.Cmd != CMD_STEERING_GIMBAL || gf.Len != 2 ||
		gf.Payload[0] != 82 || gf.Payload[1] != 118 || gf.Seq != 7 {
		t.Fatalf("gimbal frame %+v", gf)
	}
	clamped := GimbalFrame(1, 200, -3)
	if clamped.Payload[0] != 180 || clamped.Payload[1] != 0 {
		t.Fatalf("clamped gimbal = %d,%d, want 180,0", clamped.Payload[0], clamped.Payload[1])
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
	// 旧 5 字节响应：HasCaps=false
	rsp5 := NewFrame(TYPE_RSP, DEV_SYSTEM, CMD_SYSTEM_STATUS, 3, []byte{RESULT_OK, byte(MODE_OFFBOARD), 1, 50, FLAG_ARMED})
	st5, ok := DecodeStatus(rsp5)
	if !ok || st5.Mode != MODE_OFFBOARD || st5.Armed != 1 || st5.Level != 50 || st5.Flags != FLAG_ARMED || st5.HasCaps || st5.Caps != 0 {
		t.Fatalf("DecodeStatus(5B) = (%+v, %v)", st5, ok)
	}

	// 新 7 字节响应：尾部大端 u16 能力掩码
	wantCaps := CAP_STEER_SERVO | CAP_GIMBAL | CAP_IMU | CAP_OFFBOARD
	rsp7 := NewFrame(TYPE_RSP, DEV_SYSTEM, CMD_SYSTEM_STATUS, 4, []byte{
		RESULT_OK, byte(MODE_RC), 0, 30, FLAG_IMU_OK,
		byte(wantCaps >> 8), byte(wantCaps & 0xFF),
	})
	st7, ok := DecodeStatus(rsp7)
	if !ok || !st7.HasCaps || st7.Caps != wantCaps || st7.Flags != FLAG_IMU_OK {
		t.Fatalf("DecodeStatus(7B) = (%+v, %v)", st7, ok)
	}
}

func TestSteerStrategyFrame(t *testing.T) {
	ak := SteerStrategyFrame(5, true)
	if ak.Dev != DEV_CHASSIS || ak.Cmd != CMD_CHASSIS_SET_STEER || ak.Len != 1 || ak.Payload[0] != 1 || ak.Seq != 5 {
		t.Fatalf("ak frame = %+v", ak)
	}
	ar := SteerStrategyFrame(6, false)
	if ar.Dev != DEV_CHASSIS || ar.Cmd != CMD_CHASSIS_SET_STEER || ar.Len != 1 || ar.Payload[0] != 0 || ar.Seq != 6 {
		t.Fatalf("ar frame = %+v", ar)
	}
}
