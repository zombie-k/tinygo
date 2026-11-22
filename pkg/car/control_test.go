package car

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/pid"
)

func TestTrackerTurn(t *testing.T) {
	// 用 Kd=0 隔离方向与限幅；默认 Kd=800 会在较大误差时饱和。
	ctrl := pid.New(300, 0, 0)
	cfg := TrackerConfig{MaxTurnMin: 30, MaxTurnMax: 100, TurnPerLevel: 2}

	if got := TrackerTurn(100, 50, ctrl, cfg); got != -30 {
		t.Fatalf("err=100 level=50: got %d, want -30", got)
	}
	ctrl.Reset()
	if got := TrackerTurn(-100, 50, ctrl, cfg); got != 30 {
		t.Fatalf("err=-100 level=50: got %d, want 30", got)
	}
	ctrl.Reset()
	if got := TrackerTurn(200, 10, ctrl, cfg); got != -30 {
		t.Fatalf("err=200 level=10: got %d, want -30", got)
	}
	ctrl.Reset()
	if got := TrackerTurn(200, 0, ctrl, cfg); got != -30 {
		t.Fatalf("err=200 level=0: got %d, want -30", got)
	}
	ctrl.Reset()
	if got := TrackerTurn(300, 30, ctrl, cfg); got != -60 {
		t.Fatalf("err=300 level=30: got %d, want -60", got)
	}
}

func TestYawTurn(t *testing.T) {
	cases := []struct {
		err, gain int32
		want      int16
	}{
		{9000, 2, 100},
		{-9000, 2, -100},
		{9000, 0, 0},
		{500, 2, 10},
	}
	for _, tc := range cases {
		if got := YawTurn(tc.err, tc.gain); got != tc.want {
			t.Fatalf("YawTurn(%d,%d) = %d, want %d", tc.err, tc.gain, got, tc.want)
		}
	}
}

func TestYawReached(t *testing.T) {
	cases := []struct {
		delta, target, tol int32
		left               bool
		want               bool
	}{
		{-8500, 9000, 500, true, true},
		{-8499, 9000, 500, true, false},
		{8500, 9000, 500, false, true},
		{8499, 9000, 500, false, false},
		{18000, 18000, 500, false, true},
	}
	for _, tc := range cases {
		if got := YawReached(tc.delta, tc.target, tc.tol, tc.left); got != tc.want {
			t.Fatalf("YawReached(%d,%d,%d,%v) = %v, want %v",
				tc.delta, tc.target, tc.tol, tc.left, got, tc.want)
		}
	}
}
