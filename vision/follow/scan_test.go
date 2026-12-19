package follow

import (
	"math"
	"testing"
	"time"
)

// advanceNoTarget 以固定步长 dt 连续喂空检测框，直到满足 stop(cmd, dec) 或超过 maxSteps。
func advanceNoTarget(tr *Tracker, start time.Time, dt time.Duration, maxSteps int, stop func(Command, Decision) bool) (time.Time, Command, Decision, bool) {
	now := start
	var cmd Command
	var dec Decision
	for i := 0; i < maxSteps; i++ {
		now = now.Add(dt)
		cmd, dec = tr.UpdateDebug(now, nil)
		if stop != nil && stop(cmd, dec) {
			return now, cmd, dec, true
		}
	}
	return now, cmd, dec, false
}

func TestPeriodicScanFromIdleStartup(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackGimbal)
	tr := NewTracker(p)

	t0 := time.Unix(1000, 0)
	cmd, dec := tr.UpdateDebug(t0, nil)
	if dec.State != "IDLE" || cmd.Yaw != p.ForwardYaw || cmd.Pitch != p.ForwardPitch || cmd.Throttle != 0 || cmd.Turn != 0 {
		t.Fatalf("t0 mismatch: cmd=%+v dec=%+v", cmd, dec)
	}

	// 29.9s 时仍应在中位静置待机
	tBefore := t0.Add(29900 * time.Millisecond)
	cmd, dec = tr.UpdateDebug(tBefore, nil)
	if dec.State != "IDLE" || cmd.Yaw != 90 {
		t.Fatalf("expected IDLE before 30s, got state=%s yaw=%d", dec.State, cmd.Yaw)
	}

	// 满 30s 启动第一轮扫描（默认左 30° -> 右 150° -> 回中 90°）
	now := t0.Add(30 * time.Second)
	cmd, dec = tr.UpdateDebug(now, nil)
	if dec.State != "SCAN" || cmd.Seen || cmd.Throttle != 0 || cmd.Turn != 0 {
		t.Fatalf("expected SCAN at 30s, got cmd=%+v dec=%+v", cmd, dec)
	}
	if cmd.Yaw >= 90 {
		t.Fatalf("default first scan should move left (<90), got yaw=%d", cmd.Yaw)
	}

	// 追踪整轮轨迹：必须先到左端点 30°（并停顿 ScanDwell），再到右端点 150°（并停顿 ScanDwell），最后回中 90° 并退出 SCAN
	hitLeft, hitRight := false, false
	hitLeftBeforeRight := false
	leftDwellFrames, rightDwellFrames := 0, 0
	scanEnded := false
	for i := 0; i < 140; i++ {
		now = now.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateDebug(now, nil)
		if cmd.Throttle != 0 || cmd.Turn != 0 || cmd.Seen {
			t.Fatalf("chassis must stay stopped during scan/idle: cmd=%+v dec=%+v", cmd, dec)
		}
		if cmd.Yaw == 30 {
			if hitLeft && !dec.YawMoved {
				leftDwellFrames++
			}
			hitLeft = true
			if !hitRight {
				hitLeftBeforeRight = true
			}
		}
		if cmd.Yaw == 150 {
			if hitRight && !dec.YawMoved {
				rightDwellFrames++
			}
			hitRight = true
		}
		if dec.State == "IDLE" {
			scanEnded = true
			if cmd.Yaw != p.ForwardYaw || cmd.Pitch != p.ForwardPitch {
				t.Fatalf("expected centered (%d,%d) after scan completes, got pitch=%d yaw=%d", p.ForwardPitch, p.ForwardYaw, cmd.Pitch, cmd.Yaw)
			}
			break
		}
		if dec.State != "SCAN" {
			t.Fatalf("unexpected state during scan: %s", dec.State)
		}
	}
	if !hitLeft || !hitRight || !hitLeftBeforeRight || !scanEnded {
		t.Fatalf("incomplete scan trajectory: hitLeft=%v hitRight=%v leftFirst=%v ended=%v",
			hitLeft, hitRight, hitLeftBeforeRight, scanEnded)
	}
	// 默认 ScanDwell=400ms，100ms 步进下每个端点到达后应静止停顿 3 拍（100/200/300ms）
	if leftDwellFrames < 3 || rightDwellFrames < 3 {
		t.Fatalf("expected >=3 dwell frames at both endpoints (400ms @10fps), got left=%d right=%d",
			leftDwellFrames, rightDwellFrames)
	}

	// 扫完回中后继续静置 29s 不应再次扫描，满 30s 触发第二轮扫描
	waitEnd := now.Add(29 * time.Second)
	cmd, dec = tr.UpdateDebug(waitEnd, nil)
	if dec.State != "IDLE" || cmd.Yaw != 90 {
		t.Fatalf("expected IDLE during second standby window, got state=%s yaw=%d", dec.State, cmd.Yaw)
	}
	cmd, dec = tr.UpdateDebug(now.Add(30*time.Second), nil)
	if dec.State != "SCAN" {
		t.Fatalf("expected second SCAN after next 30s standby, got state=%s yaw=%d", dec.State, cmd.Yaw)
	}
}

func TestPeriodicScanAfterLostPrefersLastTargetSide(t *testing.T) {
	cases := []struct {
		name         string
		yawSign      float64
		boxX         float64
		wantFirstEnd int
		wantSecEnd   int
	}{
		{
			name:         "last_seen_right",
			yawSign:      1,
			boxX:         500, // 画面右侧 -> 逻辑右 -> YawSign=+1 对应 150°
			wantFirstEnd: 150,
			wantSecEnd:   30,
		},
		{
			name:         "last_seen_left",
			yawSign:      1,
			boxX:         60, // 画面左侧 -> 逻辑左 -> YawSign=+1 对应 30°
			wantFirstEnd: 30,
			wantSecEnd:   150,
		},
		{
			name:         "inverted_yaw_sign_right",
			yawSign:      -1,
			boxX:         500, // 画面右侧 -> 逻辑右 -> YawSign=-1 对应 30°
			wantFirstEnd: 30,
			wantSecEnd:   150,
		},
	}

	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			p := DefaultParams(640, 480)
			p.ApplyTrackMode(TrackCascade)
			p.YawSign = tc.yawSign
			tr := NewTracker(p)

			now := time.Unix(2000, 0)
			target := Box{X: tc.boxX, Y: 140, W: 80, H: 180, Score: 0.9}
			for i := 0; i < 6; i++ {
				now = now.Add(100 * time.Millisecond)
				tr.Update(now, []Box{target})
			}

			// 丢目标后先经历 HOLD -> RETURN 回中
			var centeredAt time.Time
			var ok bool
			centeredAt, _, _, ok = advanceNoTarget(tr, now, 100*time.Millisecond, 50, func(c Command, d Decision) bool {
				return d.State == "RETURN" && c.Pitch == p.ForwardPitch && c.Yaw == p.ForwardYaw
			})
			if !ok {
				t.Fatalf("gimbal failed to return to center")
			}

			// 回中后 29.5s 仍停在 RETURN 中位
			cmd, dec := tr.UpdateDebug(centeredAt.Add(29500*time.Millisecond), nil)
			if dec.State != "RETURN" || cmd.Yaw != 90 {
				t.Fatalf("expected RETURN standby before 30s, got state=%s yaw=%d", dec.State, cmd.Yaw)
			}

			// 满 30s 启动首次扫描，应优先朝目标最后消失侧端点运动
			now = centeredAt.Add(30 * time.Second)
			cmd, dec = tr.UpdateDebug(now, nil)
			if dec.State != "SCAN" {
				t.Fatalf("expected SCAN at centeredAt+30s, got state=%s", dec.State)
			}
			if (tc.wantFirstEnd > 90 && cmd.Yaw <= 90) || (tc.wantFirstEnd < 90 && cmd.Yaw >= 90) {
				t.Fatalf("first scan step went wrong direction: yaw=%d wantFirstEnd=%d", cmd.Yaw, tc.wantFirstEnd)
			}

			hitFirst, hitSecond := false, false
			firstBeforeSecond := false
			returnedToStandby := false
			for i := 0; i < 120; i++ {
				now = now.Add(100 * time.Millisecond)
				cmd, dec = tr.UpdateDebug(now, nil)
				if cmd.Yaw == tc.wantFirstEnd {
					hitFirst = true
					if !hitSecond {
						firstBeforeSecond = true
					}
				}
				if cmd.Yaw == tc.wantSecEnd {
					hitSecond = true
				}
				if dec.State == "RETURN" {
					returnedToStandby = true
					if cmd.Yaw != p.ForwardYaw || cmd.Pitch != p.ForwardPitch {
						t.Fatalf("expected center (%d,%d) after scan, got pitch=%d yaw=%d", p.ForwardPitch, p.ForwardYaw, cmd.Pitch, cmd.Yaw)
					}
					break
				}
				if dec.State != "SCAN" {
					t.Fatalf("unexpected state during scan: %s", dec.State)
				}
			}
			if !hitFirst || !hitSecond || !firstBeforeSecond || !returnedToStandby {
				t.Fatalf("trajectory mismatch: hitFirst=%v hitSecond=%v firstBeforeSecond=%v standby=%v",
					hitFirst, hitSecond, firstBeforeSecond, returnedToStandby)
			}

			// 第二轮扫描（再隔 30s）应恢复默认左优先（逻辑左：YawSign=+1 时 30°，YawSign=-1 时 150°）
			cmd, dec = tr.UpdateDebug(now.Add(30*time.Second), nil)
			if dec.State != "SCAN" {
				t.Fatalf("expected second SCAN after 30s, got state=%s", dec.State)
			}
			wantSecondRoundLeft := tc.yawSign > 0
			if wantSecondRoundLeft && cmd.Yaw >= 90 {
				t.Fatalf("second round should default left (<90), got yaw=%d", cmd.Yaw)
			}
			if !wantSecondRoundLeft && cmd.Yaw <= 90 {
				t.Fatalf("second round with YawSign=-1 should default logical left (>90), got yaw=%d", cmd.Yaw)
			}
		})
	}
}

func TestPeriodicScanAbortsImmediatelyOnTargetFound(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackGimbal)
	tr := NewTracker(p)

	t0 := time.Unix(3000, 0)
	tr.Update(t0, nil)

	// 推进到扫描中途（约 45° 左右）
	now := t0.Add(30 * time.Second)
	var cmd Command
	var dec Decision
	for i := 0; i < 16; i++ {
		now = now.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateDebug(now, nil)
	}
	if dec.State != "SCAN" || cmd.Yaw >= 60 {
		t.Fatalf("expected mid-scan away from center, got state=%s yaw=%d", dec.State, cmd.Yaw)
	}
	midScanYaw := cmd.Yaw

	// 突然在画面中心检测到人：应立即切回 TRACK，并从当前扫描角无缝接管而非硬跳回 90°
	centerPerson := Box{X: 280, Y: 140, W: 80, H: 180, Score: 0.9}
	now = now.Add(100 * time.Millisecond)
	cmd, dec = tr.UpdateDebug(now, []Box{centerPerson})
	if dec.State != "TRACK" || !cmd.Seen {
		t.Fatalf("expected immediate TRACK on target acquisition, got cmd=%+v dec=%+v", cmd, dec)
	}
	if math.Abs(float64(cmd.Yaw-midScanYaw)) > 3 {
		t.Fatalf("expected seamless yaw handoff from %d, got %d", midScanYaw, cmd.Yaw)
	}
}

func TestPeriodicScanSuppressedWhenPausedOrSingleAxisOrDisabled(t *testing.T) {
	t.Run("paused_suppresses_scan", func(t *testing.T) {
		p := DefaultParams(640, 480)
		p.ApplyTrackMode(TrackCascade)
		tr := NewTracker(p)
		tr.SetPaused(true)

		t0 := time.Unix(4000, 0)
		tr.Update(t0, nil)
		cmd, dec := tr.UpdateDebug(t0.Add(45*time.Second), nil)
		if dec.State != "PAUSED" || cmd.Yaw != 90 || cmd.Throttle != 0 || cmd.Turn != 0 {
			t.Fatalf("paused must suppress scan: cmd=%+v dec=%+v", cmd, dec)
		}

		// 解除暂停后重新开始 30s 待机计时
		tr.SetPaused(false)
		tResume := t0.Add(46 * time.Second)
		cmd, dec = tr.UpdateDebug(tResume, nil)
		if dec.State != "IDLE" || cmd.Yaw != 90 {
			t.Fatalf("expected IDLE right after unpause, got state=%s yaw=%d", dec.State, cmd.Yaw)
		}
		cmd, dec = tr.UpdateDebug(tResume.Add(30*time.Second), nil)
		if dec.State != "SCAN" {
			t.Fatalf("expected SCAN 30s after unpause, got state=%s yaw=%d", dec.State, cmd.Yaw)
		}
	})

	t.Run("single_axis_chassis_never_scans", func(t *testing.T) {
		p := DefaultParams(640, 480)
		p.ApplyTrackMode(TrackChassis) // YawEnabled = false
		tr := NewTracker(p)

		t0 := time.Unix(5000, 0)
		tr.Update(t0, nil)
		cmd, dec := tr.UpdateDebug(t0.Add(60*time.Second), nil)
		if dec.State != "IDLE" || cmd.YawSet || cmd.Turn != 0 || cmd.Throttle != 0 {
			t.Fatalf("TrackChassis must never scan: cmd=%+v dec=%+v", cmd, dec)
		}
	})

	t.Run("scan_interval_zero_disables_scan", func(t *testing.T) {
		p := DefaultParams(640, 480)
		p.ApplyTrackMode(TrackGimbal)
		p.ScanInterval = 0
		tr := NewTracker(p)

		t0 := time.Unix(6000, 0)
		tr.Update(t0, nil)
		cmd, dec := tr.UpdateDebug(t0.Add(60*time.Second), nil)
		if dec.State != "IDLE" || cmd.Yaw != 90 {
			t.Fatalf("ScanInterval=0 must disable scan: cmd=%+v dec=%+v", cmd, dec)
		}
	})
}

func TestPeriodicScanRespectsMechanicalLimitsAndFrameRate(t *testing.T) {
	t.Run("asymmetric_bounds", func(t *testing.T) {
		p := DefaultParams(640, 480)
		p.ApplyTrackMode(TrackGimbal)
		p.MinYaw = 90
		p.MaxYaw = 140
		p.ForwardYaw = 90
		p.ScanInterval = 5 * time.Second
		p.ScanHalfRangeDeg = 60
		tr := NewTracker(p)

		now := time.Unix(7000, 0)
		tr.Update(now, nil)
		now = now.Add(5 * time.Second)
		cmd, dec := tr.UpdateDebug(now, nil)
		if dec.State != "SCAN" || cmd.Yaw < 90 || cmd.Yaw > 140 {
			t.Fatalf("expected clamped SCAN in [90,140], got state=%s yaw=%d", dec.State, cmd.Yaw)
		}
		maxYaw := cmd.Yaw
		done := false
		for i := 0; i < 80; i++ {
			now = now.Add(100 * time.Millisecond)
			cmd, dec = tr.UpdateDebug(now, nil)
			if cmd.Yaw < 90 || cmd.Yaw > 140 {
				t.Fatalf("yaw out of mechanical bounds [90,140]: %d", cmd.Yaw)
			}
			if cmd.Yaw > maxYaw {
				maxYaw = cmd.Yaw
			}
			if dec.State == "IDLE" {
				done = true
				break
			}
		}
		if !done || maxYaw != 140 {
			t.Fatalf("asymmetric scan did not complete cleanly: done=%v maxYaw=%d", done, maxYaw)
		}
	})

	t.Run("framerate_independent_duration", func(t *testing.T) {
		runDuration := func(dt, dwell time.Duration) time.Duration {
			p := DefaultParams(640, 480)
			p.ApplyTrackMode(TrackGimbal)
			p.ScanInterval = 2 * time.Second
			p.ScanHalfRangeDeg = 60
			p.ScanDegPerSec = 30.0 // 运动 240° => 8.0s；叠加两端点停顿 2*dwell
			p.ScanDwell = dwell
			tr := NewTracker(p)

			now := time.Unix(8000, 0)
			tr.Update(now, nil)
			startScan, _, _, ok := advanceNoTarget(tr, now, dt, int((3*time.Second)/dt), func(_ Command, d Decision) bool {
				return d.State == "SCAN"
			})
			if !ok {
				t.Fatalf("dt=%v: failed to enter SCAN", dt)
			}
			endScan, _, _, ok := advanceNoTarget(tr, startScan, dt, int((15*time.Second)/dt), func(_ Command, d Decision) bool {
				return d.State == "IDLE"
			})
			if !ok {
				t.Fatalf("dt=%v: failed to finish SCAN", dt)
			}
			return endScan.Sub(startScan)
		}

		// 默认 400ms 停顿：8.0s + 2*0.4s = 8.8s
		d10 := runDuration(100*time.Millisecond, 400*time.Millisecond)
		d30 := runDuration(33*time.Millisecond, 400*time.Millisecond)
		if math.Abs(d10.Seconds()-8.8) > 0.3 || math.Abs(d30.Seconds()-8.8) > 0.3 {
			t.Fatalf("expected ~8.8s scan duration with 400ms dwell, got 10fps=%v 30fps=%v", d10, d30)
		}
		if math.Abs(d10.Seconds()-d30.Seconds()) > 0.25 {
			t.Fatalf("scan duration drifted across framerates: 10fps=%v 30fps=%v", d10, d30)
		}
		// ScanDwell=0 关闭停顿：纯运动 8.0s
		dNoDwell := runDuration(100*time.Millisecond, 0)
		if math.Abs(dNoDwell.Seconds()-8.0) > 0.3 {
			t.Fatalf("expected ~8.0s scan duration with dwell=0, got %v", dNoDwell)
		}
	})

	t.Run("backward_clock_jump_safe", func(t *testing.T) {
		p := DefaultParams(640, 480)
		p.ApplyTrackMode(TrackGimbal)
		tr := NewTracker(p)

		t0 := time.Unix(9000, 0)
		tr.Update(t0, nil)
		// NTP 回跳 10s：不得误触发扫描，也不应卡死后续定时
		cmd, dec := tr.UpdateDebug(t0.Add(-10*time.Second), nil)
		if dec.State != "IDLE" || cmd.Yaw != 90 {
			t.Fatalf("clock jump backward should stay IDLE: state=%s yaw=%d", dec.State, cmd.Yaw)
		}
		// 从回跳后的新锚点起满 30s 正常触发扫描
		cmd, dec = tr.UpdateDebug(t0.Add(20*time.Second), nil)
		if dec.State != "SCAN" {
			t.Fatalf("expected SCAN 30s after clock reset anchor, got state=%s", dec.State)
		}
	})
}
