// 本文件覆盖五路循迹与转向：
// 权重/镜像、多路平均、丢线符号保持与计时、LineTurn 的速度相关限幅。
// 测试名保持英文。

package control

import "testing"

// 第一阶段的原始用例。

// 验证最左/最右权重绝对值 200，且 Tracking1 在最右时权重镜像取反。
func TestLineErrorOrders(t *testing.T) {
	left := [5]bool{true, false, false, false, false}
	if e, a := LineError(left, LINE_TRACKING1_LEFTMOST); e != -200 || a != 1 {
		t.Fatalf("leftmost %d/%d", e, a)
	}
	if e, _ := LineError(left, LINE_TRACKING1_RIGHTMOST); e != 200 {
		t.Fatalf("rightmost %d", e)
	}
	right := [5]bool{false, false, false, false, true}
	if e, _ := LineError(right, LINE_TRACKING1_LEFTMOST); e != 200 {
		t.Fatalf("right %d", e)
	}
}

// 验证丢线后保持上次误差符号，并放大到固定幅值 300。
func TestLostLineKeepsLastSign(t *testing.T) {
	var st LineState
	// 先看到线在右（+200），再全白
	UpdateLine(&st, [5]bool{false, false, false, false, true}, LINE_TRACKING1_LEFTMOST, 0)
	err, active, _ := UpdateLine(&st, [5]bool{}, LINE_TRACKING1_LEFTMOST, 10)
	if active || err != 300 {
		t.Fatalf("lost err=%d active=%v", err, active)
	}
}

// 验证线在左（负误差）时转向为负，即朝左修正。
func TestLineTurnSign(t *testing.T) {
	p := NewPID(300, 0, 0, 100000)
	if got := LineTurn(-200, 50, &p); got >= 0 {
		t.Fatalf("line-left turn=%d", got)
	}
}

// 额外的循迹/误差覆盖。

// 验证中心误差 0、多路取平均、镜像取反与完全无线的 active=0。
func TestLineErrorCenterAverageAndReversed(t *testing.T) {
	center := [5]bool{false, false, true, false, false}
	if e, a := LineError(center, LINE_TRACKING1_LEFTMOST); e != 0 || a != 1 {
		t.Fatalf("center %d/%d", e, a)
	}

	two := [5]bool{true, true, false, false, false}
	if e, a := LineError(two, LINE_TRACKING1_LEFTMOST); e != -150 || a != 2 {
		t.Fatalf("average %d/%d", e, a)
	}

	right := [5]bool{false, false, false, false, true}
	if e, a := LineError(right, LINE_TRACKING1_RIGHTMOST); e != -200 || a != 1 {
		t.Fatalf("reversed %d/%d", e, a)
	}

	if e, a := LineError([5]bool{}, LINE_TRACKING1_LEFTMOST); e != 0 || a != 0 {
		t.Fatalf("empty %d/%d", e, a)
	}
}

// 验证丢线计时从首次丢线的 tick 开始、随 tick 增长，找回后计时与 Lost 清零。
func TestUpdateLineTracksLostTimeAndRecovery(t *testing.T) {
	var st LineState
	center := [5]bool{false, false, true, false, false}
	none := [5]bool{}

	err, active, lost := UpdateLine(&st, center, LINE_TRACKING1_LEFTMOST, 100)
	if err != 0 || !active || lost != 0 {
		t.Fatalf("center err=%d active=%v lost=%d", err, active, lost)
	}
	if st.Lost || !st.Active || st.LostSinceMs != 0 {
		t.Fatalf("state=%+v", st)
	}

	err, active, lost = UpdateLine(&st, none, LINE_TRACKING1_LEFTMOST, 150)
	if active || err != 0 || lost != 0 {
		t.Fatalf("newly lost err=%d active=%v lost=%d", err, active, lost)
	}
	if !st.Lost || st.LostSinceMs != 150 {
		t.Fatalf("state=%+v", st)
	}

	err, active, lost = UpdateLine(&st, none, LINE_TRACKING1_LEFTMOST, 400)
	if active || err != 0 || lost != 250 {
		t.Fatalf("lost err=%d active=%v lost=%d", err, active, lost)
	}

	left := [5]bool{true, false, false, false, false}
	err, active, lost = UpdateLine(&st, left, LINE_TRACKING1_LEFTMOST, 500)
	if err != -200 || !active || lost != 0 {
		t.Fatalf("reacquired err=%d active=%v lost=%d", err, active, lost)
	}
	if st.Lost || st.LostSinceMs != 0 || st.LastError != -200 {
		t.Fatalf("state=%+v", st)
	}
}

// 验证转向上限 = clamp(level*2,30,100)：低速保底 30、高速封顶 100。
func TestLineTurnClampsToLevelRange(t *testing.T) {
	p := NewPID(300, 0, 0, 100000)
	if got := LineTurn(200, 50, &p); got != 60 {
		t.Fatalf("level 50 turn=%d", got)
	}

	p.Reset()
	if got := LineTurn(200, 10, &p); got != 30 {
		t.Fatalf("level 10 turn=%d", got)
	}

	p.Reset()
	if got := LineTurn(-200, 90, &p); got != -60 {
		t.Fatalf("level 90 turn=%d", got)
	}

	high := NewPID(2000, 0, 0, 100000)
	if got := LineTurn(200, 90, &high); got != 100 {
		t.Fatalf("saturated turn=%d", got)
	}
}

// 验证循迹主路径 updateLine 按真实 nowMs 步长调用 ComputeErrorDt：
// 当超拍（dt=50ms，为标称 10ms 的 5 倍）时，微分项按 10/dt 缩小，避免误放大。
func TestUpdateLineUsesRealDtMs(t *testing.T) {
	cfg := Config{
		Chassis:         CHASSIS_ARCADE,
		MaxLevel:        90,
		LineKp:          0,
		LineKi:          0,
		LineKd:          500, // 纯微分：Δe=100, dt=10ms -> 50; dt=50ms -> 10
		LineMaxIntegral: 100000,
		LineLostMs:      200,
		LostLinePolicy:  LOST_LINE_SEARCH_THEN_STOP,
	}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	st.Level = 50
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}, Line: [5]bool{false, false, true, false, false}}

	// 第 1 拍：中心 (err=0)
	Update(&st, in, cfg, 100)
	// 第 2 拍超拍 50ms：右偏一步 (err=+100)，微分项 = 500 * (100 * 10 / 50) / 1000 = 10
	in.Line = [5]bool{false, false, false, true, false}
	f := Update(&st, in, cfg, 150)
	if f.Turn != 10 {
		t.Fatalf("overrun dt=50ms turn=%d, want 10 (not unscaled 50)", f.Turn)
	}
}
