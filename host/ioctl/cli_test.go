package main

import (
	"strings"
	"testing"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

func TestParseCommandV2(t *testing.T) {
	f, err := parseCommand([]string{"turn", "90", "45", "3000"}, 7)
	if err != nil {
		t.Fatalf("turn parse failed: %v", err)
	}
	if f.Dev != protocol.DEV_CHASSIS || f.Cmd != protocol.CMD_CHASSIS_TURN_ANGLE || f.Len != 5 {
		t.Fatalf("unexpected turn frame: %+v", f)
	}
	cdeg, spd, to, ok := protocol.DecodeTurnAngle(f.Payload[:f.Len])
	if !ok || cdeg != 9000 || spd != 45 || to != 3000 {
		t.Fatalf("DecodeTurnAngle got (%d,%d,%d,%v)", cdeg, spd, to, ok)
	}

	// CW right turn is negative
	fR, err := parseCommand([]string{"turn", "-45.5"}, 8)
	if err != nil {
		t.Fatalf("turn right parse failed: %v", err)
	}
	cdeg, _, _, ok = protocol.DecodeTurnAngle(fR.Payload[:fR.Len])
	if !ok || cdeg != -4550 {
		t.Fatalf("expected -4550 cdeg, got %d", cdeg)
	}

	fD, err := parseCommand([]string{"dist", "1200", "40", "1", "5000"}, 9)
	if err != nil {
		t.Fatalf("dist parse failed: %v", err)
	}
	pulses, spd, flags, to, ok := protocol.DecodeDriveDist(fD.Payload[:fD.Len])
	if !ok || pulses != 1200 || spd != 40 || flags != protocol.DRIVE_DIST_HOLD_HEADING || to != 5000 {
		t.Fatalf("DecodeDriveDist got (%d,%d,%d,%d,%v)", pulses, spd, flags, to, ok)
	}

	fG, err := parseCommand([]string{"gimbal", "75", "90"}, 10)
	if err != nil {
		t.Fatalf("gimbal parse failed: %v", err)
	}
	if fG.Dev != protocol.DEV_STEERING || fG.Cmd != protocol.CMD_STEERING_SET_GIMBAL || fG.Payload[0] != 75 || fG.Payload[1] != 90 {
		t.Fatalf("unexpected gimbal frame: %+v", fG)
	}

	fS, err := parseCommand([]string{"steer", "ak"}, 11)
	if err != nil || fS.Cmd != protocol.CMD_CHASSIS_SET_STEER_STRATEGY || fS.Payload[0] != 1 {
		t.Fatalf("unexpected steer frame: %+v err=%v", fS, err)
	}

	fSt, err := parseCommand([]string{"status"}, 12)
	if err != nil || fSt.Cmd != protocol.CMD_SYSTEM_STATUS {
		t.Fatalf("unexpected status frame: %+v err=%v", fSt, err)
	}
}

func TestParseCommandErrors(t *testing.T) {
	for _, bad := range [][]string{
		{},
		{"unknown"},
		{"turn", "400"},
		{"drive", "101", "0"},
		{"steer", "invalid"},
		{"servo", "2", "90"},
		{"gimbal", "75"},
	} {
		if _, err := parseCommand(bad, 1); err == nil {
			t.Errorf("expected error for %v", bad)
		}
	}
}

func TestFormatUsesGeneratedStrings(t *testing.T) {
	rsp := protocol.NewFrame(protocol.TYPE_RSP, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STATUS, 1,
		[]byte{byte(protocol.RESULT_OK), byte(protocol.MODE_OFFBOARD), 1, 40, protocol.FLAG_ARMED, 0x01, 0xFF})
	reply := formatReply(rsp)
	if !strings.Contains(reply, "OK") {
		t.Fatalf("expected OK in reply, got %q", reply)
	}
	st, ok := protocol.DecodeStatus(rsp)
	if !ok {
		t.Fatal("DecodeStatus failed")
	}
	line := formatStatusLine(st)
	if !strings.Contains(line, "OFFBOARD") || !strings.Contains(line, "STEER_SERVO") || !strings.Contains(line, "GIMBAL") {
		t.Fatalf("unexpected status line: %q", line)
	}
}
