package ioctrl

import "testing"

func TestTelemetryRoundTrip(t *testing.T) {
	s := Telemetry{
		DistMM:      320,
		YawCenti:    -4500,
		EncLeft:     12,
		EncRight:    -8,
		DigitalMask: (1 << BitIrFrontLeft) | (1 << BitTracking3),
		Flags:       FlagDistValid | FlagReady,
		Seq:         42,
	}
	pkt := NewTelemetryPacket(s)
	raw := pkt.Serialize()
	if raw[0] != Magic0 || raw[1] != Magic1Resp || raw[21] != EOF {
		t.Fatalf("header/tail %x", raw)
	}

	p := NewParser()
	var got *Packet
	ok := false
	for _, b := range raw {
		ok, got = p.Feed(b)
	}
	if !ok || got == nil {
		t.Fatal("parse fail")
	}
	if got.Type != DevSensorTelemetry || got.Cmd != TeleCmdPush {
		t.Fatalf("type/cmd %d %d", got.Type, got.Cmd)
	}
	tel := UnmarshalTelemetry(got.Payload[:])
	if tel.DistMM != 320 || tel.YawCenti != -4500 || tel.EncLeft != 12 || tel.EncRight != -8 {
		t.Fatalf("fields %+v", tel)
	}
	if tel.DigitalMask != s.DigitalMask || tel.Seq != 42 {
		t.Fatalf("mask/seq %+v", tel)
	}
	if tel.Layout != uint8(TeleLayoutV1) {
		t.Fatalf("layout %d", tel.Layout)
	}
	if tel.Flags&FlagDistValid == 0 || tel.Flags&FlagReady == 0 {
		t.Fatalf("flags %x", tel.Flags)
	}
}

func TestServoRoundTrip(t *testing.T) {
	pkt := NewServoSetAngle(1, 90)
	raw := pkt.SerializeRequest()
	p := NewParser()
	var got *Packet
	ok := false
	for _, b := range raw {
		ok, got = p.Feed(b)
	}
	if !ok {
		t.Fatal("parse")
	}
	ch, ang := ParseServoSetAngle(got.Payload[:])
	if ch != 1 || ang != 90 {
		t.Fatalf("%d %d", ch, ang)
	}
}

func TestParserRejectsBadChecksum(t *testing.T) {
	pkt := NewServoSetAngle(0, 10)
	raw := pkt.SerializeRequest()
	raw[20] ^= 0xFF
	p := NewParser()
	ok := false
	for _, b := range raw {
		ok, _ = p.Feed(b)
	}
	if ok {
		t.Fatal("should reject")
	}
}
