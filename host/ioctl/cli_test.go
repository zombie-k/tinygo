package main

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

func TestStatusFlagNamesAnd7BCaps(t *testing.T) {
	if got, want := statusFlagNames(1<<4), "imu"; got != want {
		t.Fatalf("statusFlagNames(bit4) = %q, want %q", got, want)
	}
	if got, want := flagNames(1<<4), "imu"; got != want {
		t.Fatalf("flagNames(bit4) = %q, want %q", got, want)
	}
	if got, want := statusFlagNames(0xFF),
		"armed,ps2,avoid,obstacle,imu,line,link,failsafe"; got != want {
		t.Fatalf("statusFlagNames(0xFF) = %q, want %q", got, want)
	}
	if got, want := statusFlagNames(0), "-"; got != want {
		t.Fatalf("statusFlagNames(0) = %q, want %q", got, want)
	}

	st5 := protocol.Status{Mode: protocol.MODE_RC, Armed: 0, Level: 40, Flags: protocol.FLAG_IMU_OK}
	if got := formatStatusLine(st5); got != "mode=rc armed=0 level=40 flags=imu" {
		t.Fatalf("formatStatusLine(5B) = %q", got)
	}
	st7 := protocol.Status{
		Mode:    protocol.MODE_OFFBOARD,
		Armed:   1,
		Level:   50,
		Flags:   protocol.FLAG_ARMED | protocol.FLAG_LINK | protocol.FLAG_IMU_OK,
		Caps:    protocol.CAP_GIMBAL | protocol.CAP_IMU | protocol.CAP_OFFBOARD,
		HasCaps: true,
	}
	if got := formatStatusLine(st7); got != "mode=offboard armed=1 level=50 flags=armed,imu,link caps=0x0106(gimbal,imu,offboard)" {
		t.Fatalf("formatStatusLine(7B) = %q", got)
	}
}

func TestParseSteerGimbalAndHeadingPICommands(t *testing.T) {
	f, err := parseCommand([]string{"steer", "ak"}, 1)
	if err != nil {
		t.Fatalf("steer ak: %v", err)
	}
	if f.Dev != protocol.DEV_CHASSIS || f.Cmd != protocol.CMD_CHASSIS_SET_STEER || f.Len != 1 || f.Payload[0] != 1 {
		t.Fatalf("steer ak frame = %+v", f)
	}
	f, err = parseCommand([]string{"steer", "ar"}, 2)
	if err != nil || f.Payload[0] != 0 {
		t.Fatalf("steer ar = (%+v, %v)", f, err)
	}

	f, err = parseCommand([]string{"gimbal", "80", "110"}, 3)
	if err != nil {
		t.Fatalf("gimbal: %v", err)
	}
	if f.Dev != protocol.DEV_STEERING || f.Cmd != protocol.CMD_STEERING_GIMBAL || f.Len != 2 || f.Payload[0] != 80 || f.Payload[1] != 110 {
		t.Fatalf("gimbal frame = %+v", f)
	}

	f, err = parseCommand([]string{"headingpi", "85", "15", "150"}, 4)
	if err != nil {
		t.Fatalf("headingpi: %v", err)
	}
	if f.Dev != protocol.DEV_CHASSIS || f.Cmd != protocol.CMD_CHASSIS_SET_HEADING_PI || f.Len != 6 {
		t.Fatalf("headingpi frame = %+v", f)
	}
	wantH := []byte{0x00, 0x55, 0x00, 0x0F, 0x00, 0x96}
	for i, b := range wantH {
		if f.Payload[i] != b {
			t.Fatalf("headingpi payload[%d] = 0x%02X, want 0x%02X", i, f.Payload[i], b)
		}
	}

	for _, bad := range [][]string{
		{"steer"},
		{"steer", "invalid"},
		{"gimbal", "80"},
		{"gimbal", "181", "90"},
		{"headingpi", "85", "15"},
	} {
		if _, err := parseCommand(bad, 1); err == nil {
			t.Fatalf("parseCommand(%v) succeeded, want error", bad)
		}
	}
}

func TestParseModeAndAliases(t *testing.T) {
	cases := []struct {
		arg  string
		want protocol.Mode
	}{
		{"rc", protocol.MODE_RC},
		{"manual", protocol.MODE_RC},
		{"auto-line", protocol.MODE_AUTO_LINE},
		{"line", protocol.MODE_AUTO_LINE},
		{"auto-avoid", protocol.MODE_AUTO_AVOID},
		{"avoid", protocol.MODE_AUTO_AVOID},
		{"auto", protocol.MODE_AUTO_AVOID},
		{"offboard", protocol.MODE_OFFBOARD},
		{"link", protocol.MODE_OFFBOARD},
	}
	for _, tc := range cases {
		f, err := parseCommand([]string{"mode", tc.arg}, 1)
		if err != nil {
			t.Fatalf("mode %s: %v", tc.arg, err)
		}
		if f.Dev != protocol.DEV_SYSTEM || f.Cmd != protocol.CMD_SYSTEM_SET_MODE || f.Payload[0] != byte(tc.want) {
			t.Fatalf("mode %s -> %+v, want %d", tc.arg, f, tc.want)
		}
	}
}

func TestParseSpeedLoopCommands(t *testing.T) {
	f, err := parseCommand([]string{"speedpid", "500", "800", "0"}, 1)
	if err != nil {
		t.Fatalf("speedpid: %v", err)
	}
	if f.Dev != protocol.DEV_CHASSIS || f.Cmd != protocol.CMD_CHASSIS_SET_SPEED_PID || f.Len != 6 {
		t.Fatalf("speedpid frame = %+v", f)
	}
	want := []byte{0x01, 0xF4, 0x03, 0x20, 0x00, 0x00}
	for i, b := range want {
		if f.Payload[i] != b {
			t.Fatalf("speedpid payload[%d] = 0x%02X, want 0x%02X", i, f.Payload[i], b)
		}
	}

	f, err = parseCommand([]string{"closedloop", "1"}, 2)
	if err != nil {
		t.Fatalf("closedloop: %v", err)
	}
	if f.Cmd != protocol.CMD_CHASSIS_SET_CLOSED_LOOP || f.Len != 1 || f.Payload[0] != 1 {
		t.Fatalf("closedloop frame = %+v", f)
	}
	f, _ = parseCommand([]string{"closedloop", "0"}, 2)
	if f.Payload[0] != 0 {
		t.Fatalf("closedloop 0 payload = %d", f.Payload[0])
	}

	f, err = parseCommand([]string{"maxpulses", "400", "380"}, 3)
	if err != nil {
		t.Fatalf("maxpulses: %v", err)
	}
	if f.Cmd != protocol.CMD_CHASSIS_SET_MAX_PULSES || f.Len != 4 {
		t.Fatalf("maxpulses frame = %+v", f)
	}
	wantP := []byte{0x01, 0x90, 0x01, 0x7C}
	for i, b := range wantP {
		if f.Payload[i] != b {
			t.Fatalf("maxpulses payload[%d] = 0x%02X, want 0x%02X", i, f.Payload[i], b)
		}
	}

	f, err = parseCommand([]string{"servo-pulse", "1", "1500"}, 4)
	if err != nil {
		t.Fatalf("servo-pulse sonar: %v", err)
	}
	if f.Dev != protocol.DEV_SONAR || f.Cmd != protocol.CMD_SONAR_SET_PULSE || f.Len != 2 ||
		f.Payload[0] != 0x05 || f.Payload[1] != 0xDC {
		t.Fatalf("servo-pulse ch1 frame = %+v", f)
	}
}

func TestParseSpeedLoopRejectsBadInputs(t *testing.T) {
	bad := [][]string{
		{"speedpid", "1", "2"},
		{"speedpid", "1", "2", "40000"},
		{"closedloop", "2"},
		{"closedloop"},
		{"maxpulses", "0", "370"},
		{"maxpulses", "370", "0"},
		{"maxpulses", "370", "65536"},
	}
	for _, words := range bad {
		if _, err := parseCommand(words, 1); err == nil {
			t.Fatalf("parseCommand(%v) succeeded, want error", words)
		}
	}
}
