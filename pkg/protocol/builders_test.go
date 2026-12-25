package protocol

import "testing"

func TestManeuverBuildersRoundTrip(t *testing.T) {
	tf := TurnAngleFrame(11, -9050, 45, 3500)
	if tf.Type != TYPE_REQ || tf.Dev != DEV_CHASSIS || tf.Cmd != CMD_CHASSIS_TURN_ANGLE || tf.Seq != 11 || tf.Len != 5 {
		t.Fatalf("TurnAngleFrame header = %+v", tf)
	}
	delta, speed, timeout, ok := DecodeTurnAngle(tf.Payload[:tf.Len])
	if !ok || delta != -9050 || speed != 45 || timeout != 3500 {
		t.Fatalf("DecodeTurnAngle = (%d, %d, %d, %v)", delta, speed, timeout, ok)
	}
	if _, _, _, ok := DecodeTurnAngle(tf.Payload[:4]); ok {
		t.Fatal("DecodeTurnAngle accepted 4B payload")
	}

	df := DriveDistFrame(12, -24000, 60, true, 8000)
	if df.Type != TYPE_REQ || df.Dev != DEV_CHASSIS || df.Cmd != CMD_CHASSIS_DRIVE_DIST || df.Seq != 12 || df.Len != 8 {
		t.Fatalf("DriveDistFrame header = %+v", df)
	}
	dist, maxSpd, flags, tmo, ok := DecodeDriveDist(df.Payload[:df.Len])
	if !ok || dist != -24000 || maxSpd != 60 || flags != DRIVE_DIST_HOLD_HEADING || tmo != 8000 {
		t.Fatalf("DecodeDriveDist = (%d, %d, %#x, %d, %v)", dist, maxSpd, flags, tmo, ok)
	}
	dfNoHold := DriveDistFrame(13, 500, 30, false, 2000)
	_, _, flags0, _, ok := DecodeDriveDist(dfNoHold.Payload[:dfNoHold.Len])
	if !ok || flags0 != 0 {
		t.Fatalf("expected flags=0, got %#x ok=%v", flags0, ok)
	}
	if _, _, _, _, ok := DecodeDriveDist(df.Payload[:7]); ok {
		t.Fatal("DecodeDriveDist accepted 7B payload")
	}
}

func TestOffboardSequences(t *testing.T) {
	seq := byte(0)
	next := func() uint8 {
		seq++
		return seq
	}

	start := OffboardStartupFrames(next)
	if len(start) != 3 ||
		start[0].Cmd != CMD_SYSTEM_SET_MODE || start[0].Payload[0] != byte(MODE_OFFBOARD) ||
		start[1].Cmd != CMD_SYSTEM_SET_READY || start[1].Payload[0] != 1 ||
		start[2].Cmd != CMD_CHASSIS_DRIVE || start[2].Payload[0] != 0 || start[2].Payload[1] != 0 {
		t.Fatalf("unexpected startup sequence: %+v", start)
	}

	stop := OffboardStopFrames(next)
	if len(stop) != 4 ||
		stop[0].Cmd != CMD_CHASSIS_DRIVE ||
		stop[1].Cmd != CMD_SYSTEM_STOP ||
		stop[2].Cmd != CMD_SYSTEM_SET_READY || stop[2].Payload[0] != 0 ||
		stop[3].Cmd != CMD_SYSTEM_SET_MODE || stop[3].Payload[0] != byte(MODE_RC) {
		t.Fatalf("unexpected stop sequence: %+v", stop)
	}
}

func TestServoGimbalAndPulseBuilders(t *testing.T) {
	sf, err := ServoAngleFrame(4, 0, 77)
	if err != nil || sf.Dev != DEV_STEERING || sf.Cmd != CMD_STEERING_SET_ANGLE || sf.Len != 1 || sf.Payload[0] != 77 {
		t.Fatalf("ch0 ServoAngleFrame = %+v err=%v", sf, err)
	}
	sonarF, err := ServoAngleFrame(5, 1, 90)
	if err != nil || sonarF.Dev != DEV_SONAR || sonarF.Cmd != CMD_SONAR_SET_SERVO || sonarF.Payload[0] != 90 {
		t.Fatalf("ch1 ServoAngleFrame = %+v err=%v", sonarF, err)
	}
	if _, err := ServoAngleFrame(6, 0, 181); err != ErrAngleOutOfRange {
		t.Fatalf("err = %v, want ErrAngleOutOfRange", err)
	}
	if _, err := ServoAngleFrame(6, 2, 90); err != ErrUnsupportedChannel {
		t.Fatalf("err = %v, want ErrUnsupportedChannel", err)
	}

	gf := GimbalFrame(7, 75, 90)
	if gf.Dev != DEV_STEERING || gf.Cmd != CMD_STEERING_SET_GIMBAL || gf.Len != 2 || gf.Payload[0] != 75 || gf.Payload[1] != 90 {
		t.Fatalf("GimbalFrame = %+v", gf)
	}
	clamped := GimbalFrame(8, 220, -10)
	if clamped.Payload[0] != 180 || clamped.Payload[1] != 0 {
		t.Fatalf("clamped = %d,%d", clamped.Payload[0], clamped.Payload[1])
	}

	p0, err := ServoPulseFrame(9, 0, 1333)
	if err != nil || p0.Cmd != CMD_STEERING_SET_PULSE || getBEU16(p0.Payload[:2]) != 1333 {
		t.Fatalf("ch0 pulse = %+v err=%v", p0, err)
	}
	p1, err := ServoPulseFrame(10, 1, 1500)
	if err != nil || p1.Dev != DEV_SONAR || p1.Cmd != CMD_SONAR_SET_PULSE || getBEU16(p1.Payload[:2]) != 1500 {
		t.Fatalf("ch1 pulse = %+v err=%v", p1, err)
	}
	if _, err := ServoPulseFrame(11, 2, 1500); err != ErrUnsupportedChannel {
		t.Fatalf("ch2 pulse err = %v", err)
	}
}

func TestDecodeStatusV2(t *testing.T) {
	wantCaps := CAP_STEER_SERVO | CAP_GIMBAL | CAP_IMU | CAP_ENCODERS | CAP_OFFBOARD
	rsp7 := NewFrame(TYPE_RSP, DEV_SYSTEM, CMD_SYSTEM_STATUS, 4, []byte{
		byte(RESULT_OK), byte(MODE_OFFBOARD), 1, 60, FLAG_ARMED | FLAG_IMU_OK,
		byte(wantCaps >> 8), byte(wantCaps & 0xFF),
	})
	st, ok := DecodeStatus(rsp7)
	if !ok || st.Mode != MODE_OFFBOARD || st.Armed != 1 || st.Level != 60 || st.Caps != wantCaps {
		t.Fatalf("DecodeStatus(7B) = (%+v, %v)", st, ok)
	}

	// Protocol v2 严格要求 7 字节完整响应
	rsp5 := NewFrame(TYPE_RSP, DEV_SYSTEM, CMD_SYSTEM_STATUS, 3, []byte{byte(RESULT_OK), byte(MODE_RC), 0, 30, 0})
	if _, ok := DecodeStatus(rsp5); ok {
		t.Fatal("DecodeStatus accepted legacy 5B response")
	}
}

func TestChassisConfigBuilders(t *testing.T) {
	lp := LinePIDFrame(1, 1500, 100, 250)
	if lp.Cmd != CMD_CHASSIS_SET_LINE_PID || lp.Len != 6 || getBE16(lp.Payload[0:2]) != 1500 {
		t.Fatalf("LinePIDFrame = %+v", lp)
	}
	hp := HeadingPIDFrame(2, 800, 50, 150)
	if hp.Cmd != CMD_CHASSIS_SET_HEADING_PID || hp.Len != 6 || getBE16(hp.Payload[4:6]) != 150 {
		t.Fatalf("HeadingPIDFrame = %+v", hp)
	}
	ss := SteerStrategyFrame(3, true)
	if ss.Cmd != CMD_CHASSIS_SET_STEER_STRATEGY || ss.Len != 1 || ss.Payload[0] != 1 {
		t.Fatalf("SteerStrategyFrame = %+v", ss)
	}
	mp := MaxPulsesFrame(4, 180, 185)
	if mp.Cmd != CMD_CHASSIS_SET_MAX_PULSES || getBEU16(mp.Payload[0:2]) != 180 || getBEU16(mp.Payload[2:4]) != 185 {
		t.Fatalf("MaxPulsesFrame = %+v", mp)
	}
}
