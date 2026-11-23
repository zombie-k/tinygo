package gamepad

import "testing"

func TestDecode(t *testing.T) {
	pkt := make([]byte, 9)
	pkt[0] = 0x01
	pkt[1] = 0x73
	pkt[2] = 0x5A
	pkt[3] = 0xFE // bit0=0 → Select 按下
	pkt[4] = 0xFF
	pkt[5] = 128
	pkt[6] = 255
	pkt[7] = 0
	pkt[8] = 128
	st, ok := Decode(pkt)
	if !ok || !st.Valid {
		t.Fatal("valid packet rejected")
	}
	if !Down(st.Buttons, BtnSelect) {
		t.Fatal("Select should be down")
	}
	if st.Sticks[AxisRX] != 0 || st.Sticks[AxisRY] != 89 || st.Sticks[AxisLX] != -90 {
		t.Fatalf("sticks = %v", st.Sticks)
	}
}

func TestDecodeInvalid(t *testing.T) {
	if _, ok := Decode([]byte{0, 0x41, 0x5A}); ok {
		t.Fatal("short packet accepted")
	}
	pkt := make([]byte, 9)
	pkt[1] = 0x41
	if _, ok := Decode(pkt); ok {
		t.Fatal("digital packet without 0x7x ID accepted")
	}
}

func TestStickPercent(t *testing.T) {
	cases := []struct {
		raw  byte
		want int16
	}{
		{128, 0}, {127, 0}, {118, 0}, {138, 0},
		{0, -90}, {255, 89}, {64, -45}, {192, 45},
	}
	for _, tc := range cases {
		if got := StickPercent(tc.raw); got != tc.want {
			t.Fatalf("StickPercent(%d) = %d, want %d", tc.raw, got, tc.want)
		}
	}
}

func TestPressed(t *testing.T) {
	var prev Buttons = 0xFFFF
	var cur Buttons = 0xFFFF &^ BtnStart // Start 按下
	if !Pressed(prev, cur, BtnStart) {
		t.Fatal("edge not detected")
	}
	if Pressed(cur, cur, BtnStart) {
		t.Fatal("held button reported as edge")
	}
}
