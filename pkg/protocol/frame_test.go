package protocol

import (
	"bytes"
	"testing"
)

// goldenPingV2 是 Protocol v2 参考帧：
// AA 55 02 01 00 01 2A 00 77 ED（REQ System.Ping，seq 0x2A，无载荷）。
// CRC8([0x02, 0x01, 0x00, 0x01, 0x2A, 0x00]) = 0x77（poly 0x07, init 0）。
var goldenPingV2 = []byte{0xAA, 0x55, 0x02, 0x01, 0x00, 0x01, 0x2A, 0x00, 0x77, 0xED}

func TestCRC8Golden(t *testing.T) {
	if got := CRC8([]byte("123456789")); got != 0xF4 {
		t.Fatalf("crc=%02X, want F4", got)
	}
	if got := CRC8(goldenPingV2[2:8]); got != goldenPingV2[8] {
		t.Fatalf("ping crc=%02X, want %02X", got, goldenPingV2[8])
	}
}

func TestEncodeAndDecodeGoldenPingV2(t *testing.T) {
	f := PingFrame(0x2A)
	var buf [MAX_FRAME]byte
	n := Encode(f, buf[:])
	if n != len(goldenPingV2) || !bytes.Equal(buf[:n], goldenPingV2) {
		t.Fatalf("n=%d got=% X want=% X", n, buf[:n], goldenPingV2)
	}

	d := NewDecoder()
	var got Frame
	var ok bool
	for _, b := range goldenPingV2 {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok {
		t.Fatal("golden ping v2 did not decode")
	}
	if got.Type != TYPE_REQ || got.Dev != DEV_SYSTEM || got.Cmd != CMD_SYSTEM_PING || got.Seq != 0x2A || got.Len != 0 {
		t.Fatalf("decoded %+v", got)
	}
}

func TestDecoderRejectsV1AndResyncs(t *testing.T) {
	cases := []struct {
		name   string
		mutate func(p []byte)
	}{
		{"reject v1 version", func(p []byte) { p[2] = 0x01 }},
		{"bad crc", func(p []byte) { p[8] ^= 0xFF }},
		{"bad tail", func(p []byte) { p[len(p)-1] = 0x00 }},
		{"len over max", func(p []byte) { p[7] = MAX_PAYLOAD + 1 }},
		{"bad type", func(p []byte) { p[3] = 0x09 }},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			d := NewDecoder()
			bad := append([]byte(nil), goldenPingV2...)
			tc.mutate(bad)
			var got Frame
			var ok bool
			for _, b := range append(bad, goldenPingV2...) {
				if got, ok = d.Feed(b); ok {
					break
				}
			}
			if !ok || got.Cmd != CMD_SYSTEM_PING || got.Seq != 0x2A {
				t.Fatalf("ok=%v got=%+v", ok, got)
			}
		})
	}
}

func TestDecoderResyncWhenFailureByteIsSync0(t *testing.T) {
	d := NewDecoder()
	stream := append([]byte{0xAA, 0x55}, goldenPingV2...)
	var got Frame
	var ok bool
	for _, b := range stream {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CMD_SYSTEM_PING {
		t.Fatalf("ok=%v got=%+v", ok, got)
	}
}

func TestDecoderResyncRecoversEmbeddedStop(t *testing.T) {
	stop := StopFrame(9)
	var stopWire [MAX_FRAME]byte
	n := Encode(stop, stopWire[:])

	// 伪造一个截断的合法前缀（LEN=12），紧随其后是真正的 10 字节 Stop 帧
	stream := []byte{SYNC0, SYNC1, VERSION, TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, 1, 12, 0x11, 0x22}
	stream = append(stream, stopWire[:n]...)
	stream = append(stream, 0x00, 0x00, 0x00)

	var d Decoder
	var got Frame
	var ok bool
	for _, b := range stream {
		if f, matched := d.Feed(b); matched {
			got = f
			ok = true
			break
		}
	}
	if !ok || got.Dev != DEV_SYSTEM || got.Cmd != CMD_SYSTEM_STOP || got.Seq != 9 {
		t.Fatalf("embedded Stop lost: ok=%v got=%+v", ok, got)
	}
}

func TestDecoderTruncatedNoiseAndArbitraryBytes(t *testing.T) {
	var d Decoder
	noise := []byte{0x00, 0xFF, 0xAA, 0x13, 0x55, 0xAA, 0xAA, 0x55, 0x01, 0x99, 0xAA}
	for _, b := range noise {
		if _, ok := d.Feed(b); ok {
			t.Fatal("noise emitted frame")
		}
	}
	for _, b := range goldenPingV2[:len(goldenPingV2)-1] {
		if _, ok := d.Feed(b); ok {
			t.Fatal("truncated frame emitted")
		}
	}
	var got Frame
	var ok bool
	for _, b := range goldenPingV2 {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CMD_SYSTEM_PING {
		t.Fatalf("resync after truncated failed: ok=%v got=%+v", ok, got)
	}
	for i := 0; i < 2048; i++ {
		d.Feed(byte(i*73 + 11))
	}
	for i := 0; i < 256; i++ {
		d.Feed(byte(i))
	}
}

func TestEncodeBoundsAndPayloadRoundTrip(t *testing.T) {
	f := PingFrame(1)
	var small [9]byte
	if n := Encode(f, small[:]); n != 0 {
		t.Fatalf("undersized Encode=%d, want 0", n)
	}
	if n := Encode(Frame{Len: MAX_PAYLOAD + 1}, make([]byte, MAX_FRAME)); n != 0 {
		t.Fatalf("oversized Len Encode=%d, want 0", n)
	}

	var payload [MAX_PAYLOAD]byte
	for i := range payload {
		payload[i] = byte(i*7 + 3)
	}
	var buf [MAX_FRAME]byte
	for n := 0; n <= MAX_PAYLOAD; n++ {
		frame := NewFrame(TYPE_RSP, DEV_CHASSIS, CMD_CHASSIS_DRIVE, byte(n), payload[:n])
		wireLen := Encode(frame, buf[:])
		if wireLen != HEADER_LEN+n+2 {
			t.Fatalf("len %d: Encode=%d", n, wireLen)
		}
		var d Decoder
		var got Frame
		var ok bool
		for _, b := range buf[:wireLen] {
			if got, ok = d.Feed(b); ok {
				break
			}
		}
		if !ok || got.Len != uint8(n) || !bytes.Equal(got.Payload[:got.Len], payload[:n]) {
			t.Fatalf("len %d round-trip failed: ok=%v got=%+v", n, ok, got)
		}
	}
}

func TestTelemetryV2GoldenLayoutAndRoundTrip(t *testing.T) {
	in := Telemetry{
		Mode:           MODE_OFFBOARD,
		Flags:          FLAG_ARMED | FLAG_IMU_OK | FLAG_CLOSED_LOOP,
		Flags2:         PackFlags2(true, true, MANEUVER_RUNNING),
		FailsafeReason: FAILSAFE_NONE,
		Throttle:       40,
		Turn:           -20,
		DistanceMM:     1234,
		SensorBits:     PackSensorBits(SENSOR_IR_LEFT|SENSOR_IR_RIGHT, 0x15),
		Level:          60,
		YawCentiDeg:    -9000,
		SpeedL:         120,
		SpeedR:         -115,
		SteerDeg:       95,
		SonarDeg:       90,
		GimbalYawDeg:   105,
		GimbalPitchDeg: 75,
		UptimeMs16:     0xBEEF,
		OdomDelta:      -321,
	}

	f := EncodeTelemetry(in, 7)
	if f.Type != TYPE_EVT || f.Dev != DEV_SYSTEM || f.Cmd != CMD_EVT_TELEMETRY || f.Seq != 7 || f.Len != TELEMETRY_LEN {
		t.Fatalf("header mismatch: %+v", f)
	}

	want := []byte{
		0x03,       // [0] Mode = MODE_OFFBOARD
		0x51,       // [1] Flags = 0x01 | 0x10 | 0x40
		0x07,       // [2] Flags2 = AK(1) | OVF(2) | MANEUVER_RUNNING(1<<2)
		0x00,       // [3] FailsafeReason = NONE
		0x28,       // [4] Throttle = +40
		0xEC,       // [5] Turn = -20
		0x04, 0xD2, // [6..7] DistanceMM = 1234
		0x57,       // [8] SensorBits = IR(0x03) | Line(0x15<<2 = 0x54)
		0x3C,       // [9] Level = 60
		0xDC, 0xD8, // [10..11] YawCentiDeg = -9000
		0x00, 0x78, // [12..13] SpeedL = +120
		0xFF, 0x8D, // [14..15] SpeedR = -115
		0x5F,       // [16] SteerDeg = 95
		0x5A,       // [17] SonarDeg = 90
		0x69,       // [18] GimbalYawDeg = 105
		0x4B,       // [19] GimbalPitchDeg = 75
		0xBE, 0xEF, // [20..21] UptimeMs16 = 0xBEEF
		0xFE, 0xBF, // [22..23] OdomDelta = -321
	}
	if !bytes.Equal(f.Payload[:TELEMETRY_LEN], want) {
		t.Fatalf("payload:\n got = % X\nwant = % X", f.Payload[:TELEMETRY_LEN], want)
	}

	out, ok := DecodeTelemetry(f)
	if !ok || out != in {
		t.Fatalf("round-trip mismatch: ok=%v got=%+v want=%+v", ok, out, in)
	}
	if out.IRMask() != 0x03 || out.LineMask() != 0x15 || out.ManeuverState() != MANEUVER_RUNNING {
		t.Fatalf("bitfields mismatch: ir=%#x line=%#x maneuver=%v", out.IRMask(), out.LineMask(), out.ManeuverState())
	}
	if !out.OffboardHealthy() {
		t.Fatal("expected OffboardHealthy true")
	}
}

func TestDecodeTelemetryRejectsNonV2LengthsAndHeaders(t *testing.T) {
	var p [MAX_PAYLOAD]byte
	// 严格拒绝 16 字节等所有非 24 字节长度载荷
	for _, n := range []uint8{0, 1, 15, 16, 17, 23, 25, 32} {
		if _, ok := DecodeTelemetry(Frame{Type: TYPE_EVT, Dev: DEV_SYSTEM, Cmd: CMD_EVT_TELEMETRY, Len: n, Payload: p}); ok {
			t.Fatalf("Len=%d decoded, want false", n)
		}
	}
	if _, ok := DecodeTelemetry(Frame{Type: TYPE_RSP, Dev: DEV_SYSTEM, Cmd: CMD_EVT_TELEMETRY, Len: TELEMETRY_LEN, Payload: p}); ok {
		t.Fatal("accepted non-EVT frame")
	}
	if _, ok := DecodeTelemetry(Frame{Type: TYPE_EVT, Dev: DEV_CHASSIS, Cmd: CMD_EVT_TELEMETRY, Len: TELEMETRY_LEN, Payload: p}); ok {
		t.Fatal("accepted non-DEV_SYSTEM frame")
	}
}

func TestEnumStringAndCapsHelpers(t *testing.T) {
	if VERSION != 0x02 || TELEMETRY_LEN != 24 || MAX_FRAME != 42 {
		t.Fatalf("unexpected v2 constants: ver=%d tel=%d max=%d", VERSION, TELEMETRY_LEN, MAX_FRAME)
	}
	if MODE_OFFBOARD.String() != "OFFBOARD" || MODE_AUTO_AVOID.IsAuto() != true || MODE_RC.IsAuto() != false {
		t.Fatal("Mode helpers mismatch")
	}
	if RESULT_OK.String() != "OK" || RESULT_UNSUPPORTED.String() != "UNSUPPORTED" {
		t.Fatal("Result.String mismatch")
	}
	if FAILSAFE_STALL.String() != "STALL" || MANEUVER_DONE.String() != "DONE" {
		t.Fatal("FailsafeReason/ManeuverState.String mismatch")
	}
	caps := CAP_STEER_SERVO | CAP_GIMBAL | CAP_OFFBOARD
	if !caps.Has(CAP_STEER_SERVO|CAP_GIMBAL) || caps.Has(CAP_LINE) {
		t.Fatal("Caps.Has mismatch")
	}
	if got := caps.String(); got != "STEER_SERVO|GIMBAL|OFFBOARD" {
		t.Fatalf("Caps.String() = %q", got)
	}
	if Caps(0).String() != "NONE" {
		t.Fatalf("Caps(0).String() = %q", Caps(0).String())
	}
}

func TestHotPathDoesNotAllocate(t *testing.T) {
	f := DriveFrame(1, 50, 10)
	var buf [MAX_FRAME]byte
	n := Encode(f, buf[:])
	var stream [MAX_FRAME]byte
	copy(stream[:], buf[:n])

	var d Decoder
	if got := testing.AllocsPerRun(1000, func() { Encode(f, buf[:]) }); got != 0 {
		t.Errorf("Encode allocates %v per run", got)
	}
	if got := testing.AllocsPerRun(1000, func() {
		for _, b := range stream[:n] {
			_, _ = d.Feed(b)
		}
	}); got != 0 {
		t.Errorf("Decoder.Feed allocates %v per run", got)
	}
	tel := Telemetry{Mode: MODE_OFFBOARD, DistanceMM: 500, YawCentiDeg: -100, UptimeMs16: 1234}
	telFrame := EncodeTelemetry(tel, 1)
	if got := testing.AllocsPerRun(1000, func() { _ = EncodeTelemetry(tel, 1) }); got != 0 {
		t.Errorf("EncodeTelemetry allocates %v per run", got)
	}
	if got := testing.AllocsPerRun(1000, func() { _, _ = DecodeTelemetry(telFrame) }); got != 0 {
		t.Errorf("DecodeTelemetry allocates %v per run", got)
	}
	if got := testing.AllocsPerRun(1000, func() { _ = TurnAngleFrame(1, -9000, 45, 3000) }); got != 0 {
		t.Errorf("TurnAngleFrame allocates %v per run", got)
	}
	if got := testing.AllocsPerRun(1000, func() { _ = DriveDistFrame(1, 1200, 50, true, 5000) }); got != 0 {
		t.Errorf("DriveDistFrame allocates %v per run", got)
	}
}
