package protocol

import (
	"bytes"
	"testing"
)

func TestCRC8Known(t *testing.T) {
	data := []byte{0x01, 0x01, 0x00, 0x01, 0x01, 0x00}
	if got := CRC8(data); got != 0x35 {
		t.Fatalf("CRC8 = 0x%02X, want 0x35", got)
	}
}

func TestEncodePingGoldenFrame(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	want := []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x01, 0x00, 0x35, 0xED}
	if n != len(want) || !bytes.Equal(buf[:n], want) {
		t.Fatalf("frame = % X, want % X", buf[:n], want)
	}
}

func TestParserRoundTrip(t *testing.T) {
	payload := []byte{1, 2, 3, 4}
	p := NewPacket(TypeReq, DevChassis, CmdChassisSetDrive, 7, payload)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	parser := NewParser()
	var got Packet
	var ok bool
	for i := 0; i < n; i++ {
		if got, ok = parser.Feed(buf[i]); ok {
			break
		}
	}
	if !ok {
		t.Fatal("packet not parsed")
	}
	if got.Type != p.Type || got.Dev != p.Dev || got.Cmd != p.Cmd ||
		got.Seq != p.Seq || got.Len != p.Len || !bytes.Equal(got.Payload[:got.Len], payload) {
		t.Fatalf("roundtrip mismatch: %+v", got)
	}
}

func TestParserResync(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 9, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	stream := append([]byte{0x00, 0xAA, 0xFF, 0xAA}, buf[:n]...)
	parser := NewParser()
	for _, b := range stream {
		if got, ok := parser.Feed(b); ok {
			if got.Seq != 9 || got.Cmd != CmdSystemPing {
				t.Fatalf("unexpected packet: %+v", got)
			}
			return
		}
	}
	t.Fatal("did not resync")
}

func TestParserBadCRC(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	buf[n-2] ^= 0xFF
	parser := NewParser()
	for i := 0; i < n; i++ {
		if _, ok := parser.Feed(buf[i]); ok {
			t.Fatal("corrupted frame accepted")
		}
	}
}

func TestParserBadTail(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	buf[n-1] = 0x00
	parser := NewParser()
	for i := 0; i < n; i++ {
		if _, ok := parser.Feed(buf[i]); ok {
			t.Fatal("bad tail accepted")
		}
	}
}

func TestEncodeSmallBuffer(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [4]byte
	if n := p.Encode(buf[:]); n != 0 {
		t.Fatalf("Encode small buffer = %d, want 0", n)
	}
}

func TestTelemetryRoundTrip(t *testing.T) {
	in := Telemetry{
		Mode:        2,
		Flags:       FlagReady | FlagPS2 | FlagAvoiding,
		Throttle:    -35,
		Turn:        42,
		DistanceMM:  1234,
		IRMask:      0x0003,
		TrackerMask: 0x0011,
		YawCentiDeg: -9000,
		SpeedL:      12,
		SpeedR:      -8,
	}
	p := NewTelemetryPacket(5, in)
	if p.Type != TypeEvt || p.Dev != DevSystem || p.Cmd != EvtTelemetry {
		t.Fatalf("telemetry header: %+v", p)
	}
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	parser := NewParser()
	var got Packet
	var ok bool
	for i := 0; i < n; i++ {
		if got, ok = parser.Feed(buf[i]); ok {
			break
		}
	}
	if !ok {
		t.Fatal("telemetry not parsed")
	}
	out, ok := ParseTelemetry(got)
	if !ok {
		t.Fatal("ParseTelemetry failed")
	}
	if out != in {
		t.Fatalf("telemetry mismatch:\n got %+v\nwant %+v", out, in)
	}
}

func TestParseTelemetryShort(t *testing.T) {
	if _, ok := ParseTelemetry(NewPacket(TypeEvt, DevSystem, EvtTelemetry, 1, []byte{1, 2})); ok {
		t.Fatal("short telemetry accepted")
	}
}
