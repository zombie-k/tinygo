package car

import (
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/pid"
)

// TestTrackerTurn 验证循迹 PID 的符号约定（err>0 输出左转/负值）与
// level*TurnPerLevel 动态限幅（含 level=0 时落到 MaxTurnMin 下限）。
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

// TestYawTurn 验证偏航比例公式 turn=err(0.01°)*gain/100 及 ±100 饱和。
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

// TestDriveAllowed 验证 ready/模式/PS2 连接/stopOnLinkLoss 组合下的
// 驱动许可真值表。
func TestDriveAllowed(t *testing.T) {
	cases := []struct {
		name           string
		ready, conn    bool
		mode           Mode
		stopOnLinkLoss bool
		want           bool
	}{
		{"not ready", false, true, ModeManual, true, false},
		{"not ready link", false, false, ModeLink, true, false},
		{"link no ps2", true, false, ModeLink, true, true},
		{"link ps2", true, true, ModeLink, true, true},
		{"manual no ps2", true, false, ModeManual, true, false},
		{"manual ps2", true, true, ModeManual, true, true},
		{"tracker no ps2 stop", true, false, ModeTracker, true, false},
		{"tracker no ps2 no stop", true, false, ModeTracker, false, true},
		{"tracker ps2", true, true, ModeTracker, true, true},
		{"auto no ps2 stop", true, false, ModeAuto, true, false},
		{"auto no ps2 no stop", true, false, ModeAuto, false, true},
		{"auto ps2", true, true, ModeAuto, true, true},
	}
	for _, tc := range cases {
		if got := DriveAllowed(tc.ready, tc.conn, tc.mode, tc.stopOnLinkLoss); got != tc.want {
			t.Fatalf("%s: DriveAllowed(%v,%v,%d,%v) = %v, want %v",
				tc.name, tc.ready, tc.conn, tc.mode, tc.stopOnLinkLoss, got, tc.want)
		}
	}
}

// TestLinkExpired 验证零值时间视为已过期，以及严格大于的超时边界：
// 恰好等于 timeout 仍有效，超过 1ms 才过期。
func TestLinkExpired(t *testing.T) {
	base := time.Unix(1000, 0)
	const timeout = 500 * time.Millisecond
	cases := []struct {
		name string
		now  time.Time
		last time.Time
		want bool
	}{
		{"zero last", base, time.Time{}, true},
		{"fresh", base, base, false},
		{"under timeout", base.Add(499 * time.Millisecond), base, false},
		{"exactly timeout", base.Add(timeout), base, false},
		{"over timeout", base.Add(timeout + time.Millisecond), base, true},
	}
	for _, tc := range cases {
		if got := LinkExpired(tc.now, tc.last, timeout); got != tc.want {
			t.Fatalf("%s: LinkExpired = %v, want %v", tc.name, got, tc.want)
		}
	}
}

// TestYawReached 验证左右方向的容差边界，包括恰好落在 threshold
// （8500/-8500）时即判定到位。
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
