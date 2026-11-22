package car

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/pid"
)

// TestManualOutput 验证 level 只缩放油门一次、转向由 SteeringGainPct
// 独立缩放，以及障碍上限只压前进、不影响倒车。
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

// TestTrackerOutput 验证循迹油门直接等于 level，转向复用 TrackerTurn
// 的符号与限幅结果。
func TestTrackerOutput(t *testing.T) {
	ctrl := pid.New(300, 0, 0)
	cfg := TrackerConfig{MaxTurnMin: 30, MaxTurnMax: 100, TurnPerLevel: 2}
	th, tu := TrackerOutput(100, 50, ctrl, cfg)
	if th != 50 || tu != -30 {
		t.Fatalf("got (%d,%d), want (50,-30)", th, tu)
	}
}

// TestLinkOutput 验证 Link 模式越界的油门/转向被夹到 ±100。
func TestLinkOutput(t *testing.T) {
	th, tu := LinkOutput(120, -130)
	if th != 100 || tu != -100 {
		t.Fatalf("got (%d,%d), want (100,-100)", th, tu)
	}
}
