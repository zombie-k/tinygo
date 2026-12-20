// 本文件覆盖安全状态机：
// PS2 三连败判定、Offboard 链路超时与宽限、Stop/SetMode 的复位与锁存语义、
// HostAllows 权限表以及 ApplySafety 最终门控。

package control

import "testing"

// 第三阶段的原始用例。

// 验证曾连接过的接收机连续 3 次失败会 disarm 并锁存 PS2Lost。
func TestPS2LossDisarms(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, in, cfg, int64(i*50))
	}
	if st.Armed || !st.Safety.Failsafe || st.Safety.Reason != FAILSAFE_PS2_LOST {
		t.Fatalf("state=%+v", st.Safety)
	}
}

// 验证上电从未连上过 PS2 时，连续读取失败不算故障、也不会武装。
func TestBootNoPS2IsNotFailsafe(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, in, cfg, int64(i*50))
	}
	if st.Safety.Failsafe || st.Armed {
		t.Fatalf("state=%+v", st.Safety)
	}
}

// 验证权限表：读写/停车总是允许，驾驶仅 Offboard，调参仅未武装或 Offboard。
func TestHostAllows(t *testing.T) {
	st := NewState(Config{MaxLevel: 90})
	if !HostAllows(&st, PERM_READ) || !HostAllows(&st, PERM_STOP) {
		t.Fatal("read/stop")
	}
	if HostAllows(&st, PERM_DRIVE) {
		t.Fatal("drive disarmed")
	}
	st.Armed = true
	if HostAllows(&st, PERM_TUNE) {
		t.Fatal("tune armed")
	}
	st.Mode = MODE_OFFBOARD
	if !HostAllows(&st, PERM_DRIVE) || !HostAllows(&st, PERM_TUNE) {
		t.Fatal("link")
	}
}

// 额外的安全/权限覆盖。

// 验证成功读取后标记“曾连接”、PS2OK 且失败计数清零。
func TestPS2SuccessMarksConnectedAndResetsCount(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	bad := Inputs{PS2: PS2Input{Attempted: true}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, bad, cfg, int64(i*50))
	}
	if st.Failsafe || st.PS2EverConnected {
		t.Fatalf("boot no-PS2 state=%+v", st.Safety)
	}

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 200)
	if !st.PS2EverConnected || !st.PS2OK || st.PS2FailCount != 0 {
		t.Fatalf("after success state=%+v count=%d", st.Safety, st.PS2FailCount)
	}
}

// 验证 PS2 恢复只清除 PS2Lost 锁存，绝不自动重新武装。
func TestPS2SuccessClearsLostButKeepsDisarmed(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Armed = true
	bad := Inputs{PS2: PS2Input{Attempted: true}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, bad, cfg, int64(i*50))
	}
	if !st.Failsafe || st.Armed {
		t.Fatalf("state=%+v", st.Safety)
	}

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 200)
	if st.Failsafe || st.Reason != FAILSAFE_NONE {
		t.Fatalf("failsafe not cleared: %+v", st.Safety)
	}
	if st.Armed {
		t.Fatal("PS2 recovery must not auto-arm")
	}
}

// 验证 PS2 成功读取不会清除其他原因的锁存（例如 Stop 的 Disarmed）。
func TestPS2SuccessKeepsOtherFailsafe(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Failsafe = true
	st.Reason = FAILSAFE_DISARMED

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 0)
	if !st.Failsafe || st.Reason != FAILSAFE_DISARMED {
		t.Fatalf("non-PS2 failsafe cleared: %+v", st.Safety)
	}
}

// 验证未达 3 次失败前恢复读取：不锁存，且武装状态保持。
func TestPS2TwoFailuresThenSuccessDoesNotLatch(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Armed = true
	bad := Inputs{PS2: PS2Input{Attempted: true}}
	UpdateSafety(&st, bad, cfg, 0)
	UpdateSafety(&st, bad, cfg, 50)
	if st.Failsafe {
		t.Fatalf("latched too early: %+v", st.Safety)
	}

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 100)
	if st.Failsafe || st.PS2FailCount != 0 || !st.Armed {
		t.Fatalf("state=%+v count=%d", st.Safety, st.PS2FailCount)
	}
}

// 验证 Offboard 模式完全忽略 PS2：掉线不锁存、不 disarm、不累计失败次数。
func TestLinkIgnoresPS2(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90, StopOnLinkLoss: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	st.PS2EverConnected = true
	SetMode(&st, cfg, MODE_OFFBOARD, 0)
	st.Armed = true

	in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 1; i <= 3; i++ {
		UpdateSafety(&st, in, cfg, int64(i*50))
	}
	if st.Mode != MODE_OFFBOARD || !st.Armed || st.Failsafe {
		t.Fatalf("link state=%+v", st.Safety)
	}
	if st.PS2FailCount != 0 {
		t.Fatalf("PS2 failures counted in Link: %d", st.PS2FailCount)
	}
}

// 验证 Offboard 链路超时：disarm、锁存 LinkLost、退回 RC，并清空循迹/避障/PID。
func TestLinkTimeoutStopsAndExits(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90, StopOnLinkLoss: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	st.PID = NewPID(1000, 1000, 0, 100000)
	SetMode(&st, cfg, MODE_OFFBOARD, 1000)
	st.Armed = true
	st.PID.ComputeError(100)
	st.Line = LineState{LastError: 200, Lost: true, LostSinceMs: 5, Active: true}
	st.Avoid = AvoidState{Phase: AVOID_TURN, AngleIndex: 2}

	in := Inputs{Host: HostInput{LastDriveMs: 0}}
	UpdateSafety(&st, in, cfg, 1400) // 距 LinkStartMs 400ms
	if st.Mode != MODE_OFFBOARD || !st.Armed || st.Failsafe {
		t.Fatalf("premature timeout: mode=%d state=%+v", st.Mode, st.Safety)
	}

	UpdateSafety(&st, in, cfg, 1600) // 距 LinkStartMs 600ms
	if st.Mode != MODE_RC || st.Armed || !st.Failsafe || st.Reason != FAILSAFE_LINK_LOST {
		t.Fatalf("timeout mode=%d state=%+v", st.Mode, st.Safety)
	}
	if st.Line != (LineState{}) || st.Avoid != (AvoidState{}) {
		t.Fatalf("line/avoid not reset: %+v %+v", st.Line, st.Avoid)
	}
	if got := st.PID.ComputeError(0); got != 0 {
		t.Fatalf("PID not reset: %d", got)
	}
}

// 验证超时基准取 max(最近驾驶命令, 进入 Offboard 时刻)，心跳可延长窗口。
func TestLinkTimeoutUsesHostOrLinkStart(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90, StopOnLinkLoss: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	SetMode(&st, cfg, MODE_OFFBOARD, 0)
	st.Armed = true

	in := Inputs{Host: HostInput{LastDriveMs: 300}}
	UpdateSafety(&st, in, cfg, 700) // 距最近驾驶命令 400ms
	if st.Mode != MODE_OFFBOARD || !st.Armed {
		t.Fatalf("premature timeout: mode=%d state=%+v", st.Mode, st.Safety)
	}

	UpdateSafety(&st, in, cfg, 900) // 距最近驾驶命令 600ms
	if st.Mode != MODE_RC || st.Armed || st.Reason != FAILSAFE_LINK_LOST {
		t.Fatalf("timeout mode=%d state=%+v", st.Mode, st.Safety)
	}
}

// 验证 Stop 锁存 Disarmed 且不改模式；Offboard 下重启链路宽限窗口。
func TestStop(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90, LinkTimeoutMs: 500}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true

	Stop(&st, 123)
	if st.Armed || !st.Failsafe || st.Reason != FAILSAFE_DISARMED {
		t.Fatalf("state=%+v", st.Safety)
	}
	if st.Mode != MODE_AUTO_LINE {
		t.Fatalf("mode changed to %d", st.Mode)
	}

	link := NewState(cfg)
	SetMode(&link, cfg, MODE_OFFBOARD, 100)
	link.Armed = true
	Stop(&link, 200)
	if link.Mode != MODE_OFFBOARD || link.Armed || !link.Failsafe {
		t.Fatalf("link stop mode=%d state=%+v", link.Mode, link.Safety)
	}
	// Offboard 中的 Stop 会刷新链路丢失计时，给上位机再次发送 SetReady 的机会。
	UpdateSafety(&link, Inputs{Host: HostInput{LastDriveMs: 0}}, cfg, 650)
	if link.Mode != MODE_OFFBOARD || link.Reason != FAILSAFE_DISARMED {
		t.Fatalf("stop grace lost: mode=%d state=%+v", link.Mode, link.Safety)
	}
}

// 验证 SetMode：不支持/非法模式回退 RC，切换一律 disarm 并复位控制器，
// 且回退不会清除已有故障锁存。
func TestSetModeResetsAndFallsBack(t *testing.T) {
	cfg := Config{MaxLevel: 90} // AllowAuto 与 AllowLink 均为 false
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	st.PID = NewPID(1000, 1000, 0, 100000)
	st.PID.ComputeError(100)
	st.Line = LineState{LastError: 200, Lost: true, LostSinceMs: 5, Active: true}
	st.Avoid = AvoidState{Phase: AVOID_TURN, AngleIndex: 2}

	SetMode(&st, cfg, MODE_AUTO_AVOID, 100)
	if st.Mode != MODE_RC {
		t.Fatalf("disallowed auto mode=%d", st.Mode)
	}
	if st.Armed {
		t.Fatal("SetMode must disarm")
	}
	if st.Line != (LineState{}) || st.Avoid != (AvoidState{}) {
		t.Fatalf("line/avoid not reset: %+v %+v", st.Line, st.Avoid)
	}
	if got := st.PID.ComputeError(0); got != 0 {
		t.Fatalf("PID not reset: %d", got)
	}

	cfg.Caps |= CAP_AUTO_AVOID
	SetMode(&st, cfg, MODE_AUTO_AVOID, 100)
	if st.Mode != MODE_AUTO_AVOID {
		t.Fatalf("allowed auto mode=%d", st.Mode)
	}

	failsafe := NewState(cfg)
	failsafe.Failsafe = true
	failsafe.Reason = FAILSAFE_PS2_LOST
	SetMode(&failsafe, cfg, MODE_OFFBOARD, 100)
	if failsafe.Mode != MODE_RC {
		t.Fatalf("disallowed link mode=%d", failsafe.Mode)
	}
	if !failsafe.Failsafe || failsafe.Reason != FAILSAFE_PS2_LOST {
		t.Fatalf("fallback cleared failsafe: %+v", failsafe.Safety)
	}

	SetMode(&st, cfg, Mode(99), 100)
	if st.Mode != MODE_RC {
		t.Fatalf("invalid mode=%d", st.Mode)
	}
}

// 验证进入 Offboard 清 PS2Lost 并记录 LinkStartMs、但保持 disarm；离开 Link 保持 disarm。
func TestSetModeLinkEntryAndExit(t *testing.T) {
	cfg := Config{Caps: CAP_LINE | CAP_OFFBOARD, MaxLevel: 90}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Failsafe = true
	st.Reason = FAILSAFE_PS2_LOST
	st.Armed = true
	st.PS2FailCount = 3

	SetMode(&st, cfg, MODE_OFFBOARD, 1000)
	if st.Mode != MODE_OFFBOARD {
		t.Fatalf("mode=%d", st.Mode)
	}
	if st.Armed {
		t.Fatal("entering Link must stay disarmed")
	}
	if st.Failsafe || st.Reason != FAILSAFE_NONE {
		t.Fatalf("failsafe not cleared: %+v", st.Safety)
	}
	if st.LinkStartMs != 1000 {
		t.Fatalf("LinkStartMs=%d", st.LinkStartMs)
	}
	if st.PS2FailCount != 0 {
		t.Fatalf("PS2FailCount=%d", st.PS2FailCount)
	}

	st.Armed = true
	SetMode(&st, cfg, MODE_AUTO_LINE, 2000)
	if st.Mode != MODE_AUTO_LINE || st.Armed {
		t.Fatalf("exit link mode=%d armed=%v", st.Mode, st.Armed)
	}
}

// 验证权限表完整矩阵（含故障状态与未知权限）。
func TestHostAllowsTable(t *testing.T) {
	cfg := Config{MaxLevel: 90}

	st := NewState(cfg)
	if !HostAllows(&st, PERM_TUNE) {
		t.Fatal("tune disarmed non-Link should be allowed")
	}

	st.Armed = true
	if !HostAllows(&st, PERM_READ) || !HostAllows(&st, PERM_STOP) {
		t.Fatal("read/stop must always be allowed")
	}
	if HostAllows(&st, PERM_TUNE) {
		t.Fatal("tune armed non-Link must be rejected")
	}
	if HostAllows(&st, PERM_DRIVE) {
		t.Fatal("drive outside Link must be rejected")
	}

	st.Failsafe = true
	if !HostAllows(&st, PERM_READ) || !HostAllows(&st, PERM_STOP) {
		t.Fatal("failsafe must not block read/stop")
	}

	st.Mode = MODE_OFFBOARD
	if !HostAllows(&st, PERM_DRIVE) || !HostAllows(&st, PERM_TUNE) {
		t.Fatal("Link must allow drive and tune")
	}

	if HostAllows(&st, HostPermission(99)) {
		t.Fatal("unknown permission must be rejected")
	}
}

// 验证 ApplySafety 最终门控：未武装或故障时清零运动并回中，武装且无故障时放行。
func TestApplySafety(t *testing.T) {
	st := NewState(Config{MaxLevel: 90})
	f := DriveFrame{
		Mode:       MODE_AUTO_LINE,
		Throttle:   50,
		Turn:       20,
		Left:       40,
		Right:      60,
		Steering:   30,
		SonarAngle: 135,
		Flags:      FLAG_LINE_ACTIVE,
	}
	want := DriveFrame{Mode: MODE_AUTO_LINE, SonarAngle: 90, Flags: FLAG_LINE_ACTIVE}

	if got := ApplySafety(&st, f); got != want {
		t.Fatalf("disarmed got %+v", got)
	}

	st.Armed = true
	if got := ApplySafety(&st, f); got != f {
		t.Fatalf("armed got %+v", got)
	}

	st.Failsafe = true
	if got := ApplySafety(&st, f); got != want {
		t.Fatalf("failsafe got %+v", got)
	}
}

// 验证 LinkTimeoutMs<=0 时使用默认 500ms 超时，而不是关闭超时判定。
func TestLinkTimeoutZeroUsesDefault(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90, StopOnLinkLoss: true} // LinkTimeoutMs=0
	st := NewState(cfg)
	SetMode(&st, cfg, MODE_OFFBOARD, 1000)
	st.Armed = true

	in := Inputs{}
	UpdateSafety(&st, in, cfg, 1400) // 距 LinkStartMs 400ms
	if st.Mode != MODE_OFFBOARD || !st.Armed || st.Failsafe {
		t.Fatalf("premature timeout: mode=%d state=%+v", st.Mode, st.Safety)
	}

	UpdateSafety(&st, in, cfg, 1600) // 距 LinkStartMs 600ms
	if st.Mode != MODE_RC || st.Armed || !st.Failsafe || st.Reason != FAILSAFE_LINK_LOST {
		t.Fatalf("default timeout missed: mode=%d state=%+v", st.Mode, st.Safety)
	}
}

// 验证进入 Offboard 只清除 PS2Lost；Disarmed/LinkLost/Protocol 等锁存必须保留，
// 且进入 Offboard 仍保持 disarm（武装只能由 SetReady(true) 完成）。
func TestSetModeLinkEntryKeepsOtherFailsafes(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90}
	for _, reason := range []FailsafeReason{FAILSAFE_DISARMED, FAILSAFE_LINK_LOST, FAILSAFE_PROTOCOL} {
		st := NewState(cfg)
		st.Failsafe = true
		st.Reason = reason
		SetMode(&st, cfg, MODE_OFFBOARD, 100)
		if st.Mode != MODE_OFFBOARD {
			t.Fatalf("reason %d: mode=%d, want Link", reason, st.Mode)
		}
		if st.Armed {
			t.Fatalf("reason %d: entering Link must stay disarmed", reason)
		}
		if !st.Failsafe || st.Reason != reason {
			t.Fatalf("reason %d: latch cleared on Link entry: %+v", reason, st.Safety)
		}
	}

	// PS2Lost 是进入 Offboard 唯一会清除的锁存。
	st := NewState(cfg)
	st.Failsafe = true
	st.Reason = FAILSAFE_PS2_LOST
	SetMode(&st, cfg, MODE_OFFBOARD, 100)
	if st.Mode != MODE_OFFBOARD {
		t.Fatalf("mode=%d, want Link", st.Mode)
	}
	if st.Failsafe || st.Reason != FAILSAFE_NONE {
		t.Fatalf("PS2Lost not cleared: %+v", st.Safety)
	}
}

// 验证非法模式（>MODE_OFFBOARD）回退 RC 并锁存 FAILSAFE_MODE_CHANGE；
// 合法但车型不支持的模式只回退，不额外锁存。
func TestSetModeInvalidModeLatchesFailsafe(t *testing.T) {
	cfg := Config{MaxLevel: 90}

	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	SetMode(&st, cfg, Mode(99), 100)
	if st.Mode != MODE_RC || st.Armed {
		t.Fatalf("invalid mode=%d armed=%v", st.Mode, st.Armed)
	}
	if !st.Failsafe || st.Reason != FAILSAFE_MODE_CHANGE {
		t.Fatalf("invalid mode did not latch: %+v", st.Safety)
	}

	// AllowAuto=false 的 AutoAvoid 属合法模式，回退不应产生新的锁存。
	st = NewState(cfg)
	SetMode(&st, cfg, MODE_AUTO_AVOID, 100)
	if st.Mode != MODE_RC {
		t.Fatalf("disallowed auto mode=%d", st.Mode)
	}
	if st.Failsafe || st.Reason != FAILSAFE_NONE {
		t.Fatalf("supported fallback latched: %+v", st.Safety)
	}
}

// 验证 Offboard 模式只用 PS2 在线位刷新 PS2OK（状态/遥测活性），PS2 丢失
// 不触发 failsafe、不累计失败次数、也不影响武装。
func TestLinkTracksPS2WithoutFailsafe(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90, StopOnLinkLoss: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	st.PS2EverConnected = true
	SetMode(&st, cfg, MODE_OFFBOARD, 0)
	st.Armed = true

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 100)
	if !st.PS2OK {
		t.Fatal("Link PS2OK not set on a present PS2")
	}

	bad := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 1; i <= 4; i++ {
		UpdateSafety(&st, bad, cfg, int64(100+i*10))
	}
	if st.Mode != MODE_OFFBOARD || !st.Armed || st.Failsafe {
		t.Fatalf("PS2 loss in Link must not trigger failsafe: mode=%d state=%+v", st.Mode, st.Safety)
	}
	if st.PS2OK {
		t.Fatal("Link PS2OK not cleared when PS2 is absent")
	}
	if st.PS2FailCount != 0 {
		t.Fatalf("PS2 failures counted in Link: %d", st.PS2FailCount)
	}
}
