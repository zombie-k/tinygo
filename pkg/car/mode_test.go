package car

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/pid"
)

func TestManualOutput(t *testing.T) {
	cfg := ManualConfig{Level: 50, SteeringGainPct: 100, ObstacleThrottleCap: 30}
	th, tu := ManualOutput(90, 90, false, cfg)
	if th != 45 || tu != 90 {
		t.Fatalf("no obstacle: got (%d,%d), want (45,90)", th, tu)
	}
	th, _ = ManualOutput(90, 0, true, cfg)
	if th != 30 {
		t.Fatalf("obstacle cap: got %d, want 30", th)
	}
	th, _ = ManualOutput(-90, 0, true, cfg)
	if th != -45 {
		t.Fatalf("reverse not capped: got %d, want -45", th)
	}
	th, tu = ManualOutput(0, 0, false, cfg)
	if th != 0 || tu != 0 {
		t.Fatalf("center: got (%d,%d)", th, tu)
	}
}

func TestTrackerOutput(t *testing.T) {
	ctrl := pid.New(300, 0, 0)
	cfg := TrackerConfig{MaxTurnMin: 30, MaxTurnMax: 100, TurnPerLevel: 2}
	th, tu := TrackerOutput(100, 50, ctrl, cfg)
	if th != 50 || tu != -30 {
		t.Fatalf("got (%d,%d), want (50,-30)", th, tu)
	}
}

func TestLinkOutput(t *testing.T) {
	th, tu := LinkOutput(120, -130)
	if th != 100 || tu != -100 {
		t.Fatalf("got (%d,%d), want (100,-100)", th, tu)
	}
}
