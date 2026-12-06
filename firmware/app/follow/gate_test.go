package main

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/control"
)

func TestGateDrive(t *testing.T) {
	const irLimit int16 = 30
	const obstacleMM int32 = 350
	cases := []struct {
		name        string
		th, turn    int16
		irL, irR    bool
		sonar       int32
		valid       bool
		left, right int16
		obstacle    bool
	}{
		{"clear", 50, 10, false, false, 0, false, 60, 40, false},
		{"ir", 80, 10, true, false, 0, false, 40, 20, true},
		{"ir below limit still flags obstacle", 20, 0, true, false, 0, false, 20, 20, true},
		{"sonar 349", 40, 10, false, false, 349, true, 0, 0, true},
		{"sonar 350", 40, 10, false, false, 350, true, 50, 30, false},
		{"sonar invalid", 40, 0, false, false, 100, false, 40, 40, false},
		{"ir then sonar", 80, 0, true, true, 200, true, 0, 0, true},
		{"reverse", -20, 0, true, true, 100, true, -20, -20, false},
	}
	for _, tc := range cases {
		th, turn, obs := GateDrive(tc.th, tc.turn, tc.irL, tc.irR, tc.sonar, tc.valid, irLimit, obstacleMM)
		left, right := control.ArcadeMix(th, turn)
		if left != tc.left || right != tc.right || obs != tc.obstacle {
			t.Fatalf("%s: wheels %d,%d obs %v (th %d turn %d)", tc.name, left, right, obs, th, turn)
		}
	}

	// follow 默认 irLimit=0 时，前向 IR 直接停车且不保留转向
	if th, turn, obs := GateDrive(25, 30, true, false, 0, false, 0, obstacleMM); th != 0 || turn != 0 || !obs {
		t.Fatalf("irLimit=0 stop failed: th=%d turn=%d obs=%v", th, turn, obs)
	}
	// WheelSet 门控：正向轮速遇超声 <350mm 或 irLimit=0 时急停，倒车放行
	if l, r, obs := GateWheel(40, 40, false, false, 200, true, 0, obstacleMM); l != 0 || r != 0 || !obs {
		t.Fatalf("GateWheel sonar stop failed: %d,%d obs=%v", l, r, obs)
	}
	if l, r, obs := GateWheel(20, 10, true, false, 0, false, 0, obstacleMM); l != 0 || r != 0 || !obs {
		t.Fatalf("GateWheel IR stop failed: %d,%d obs=%v", l, r, obs)
	}
	if l, r, obs := GateWheel(-20, -20, true, true, 100, true, 0, obstacleMM); l != -20 || r != -20 || obs {
		t.Fatalf("GateWheel reverse failed: %d,%d obs=%v", l, r, obs)
	}
}
