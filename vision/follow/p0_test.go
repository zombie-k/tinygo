package follow

import (
	"math"
	"testing"
	"time"
)

func TestPhysicalDistanceThrottleCurveAndVFOV(t *testing.T) {
	p := DefaultParams(640, 480)
	p.BoxFilterMinCutoff = 0
	p.ThrottleMaxAccelPerSec = 0

	// 1. 窄视角 VFOV=33.1° 下，无关键点 YOLOv8n（含近距裁切宽代理）在 1.0m / 1.5m / 2.2m / 3.0m 的油门曲线
	focal33, ok := focalLengthPx(p)
	if !ok {
		t.Fatal("focalLengthPx failed")
	}
	makePersonAt := func(distMM float64) Box {
		w := p.TorsoWidthMM * focal33 / distMM
		h := p.PersonHeightMM * focal33 / distMM
		y := 240 - h/2
		if h >= p.FrameH {
			h = p.FrameH
			y = 0
		}
		return Box{X: 320 - w/2, Y: y, W: w, H: h, Score: 0.9}
	}

	c10, d10 := NewTracker(p).UpdateDebug(time.Unix(10, 0), []Box{makePersonAt(1000)})
	c15, d15 := NewTracker(p).UpdateDebug(time.Unix(10, 0), []Box{makePersonAt(1500)})
	c22, d22 := NewTracker(p).UpdateDebug(time.Unix(10, 0), []Box{makePersonAt(2200)})
	c30, d30 := NewTracker(p).UpdateDebug(time.Unix(10, 0), []Box{makePersonAt(3000)})

	if c10.Throttle != 0 || d10.EffectiveDistMM > 1100 {
		t.Fatalf("1.0m want stop: cmd=%+v effDist=%.0f", c10, d10.EffectiveDistMM)
	}
	if c15.Throttle < p.MinMoveThrottle || c15.Throttle >= p.MaxThrottle {
		t.Fatalf("1.5m want throttle in [%d,%d), got %d (effDist=%.0f)", p.MinMoveThrottle, p.MaxThrottle, c15.Throttle, d15.EffectiveDistMM)
	}
	if c22.Throttle <= c15.Throttle || c22.Throttle >= p.MaxThrottle {
		t.Fatalf("2.2m want throttle in (%d,%d), got %d (effDist=%.0f)", c15.Throttle, p.MaxThrottle, c22.Throttle, d22.EffectiveDistMM)
	}
	if c30.Throttle != p.MaxThrottle {
		t.Fatalf("3.0m want MaxThrottle=%d, got %d (effDist=%.0f)", p.MaxThrottle, c30.Throttle, d30.EffectiveDistMM)
	}

	// 2. 换装广角镜头（VFOV=67°）时，估距必须动态读取 Params.VFOVDeg 而非硬编码 33.1°
	pWide := p
	pWide.VFOVDeg = 67
	focal67, _ := focalLengthPx(pWide)
	wideAt1500 := Box{
		X: 320 - 50, Y: 240 - (pWide.PersonHeightMM*focal67/1500)/2,
		W: 100, H: pWide.PersonHeightMM * focal67 / 1500, Score: 0.9,
	}
	_, dWide := NewTracker(pWide).UpdateDebug(time.Unix(10, 0), []Box{wideAt1500})
	if math.Abs(dWide.BoxDistMM-1500) > 25 {
		t.Fatalf("VFOVDeg=67 distance mismatch: got %.1fmm, want ~1500mm", dWide.BoxDistMM)
	}
}

func TestSensorFusionC1SoftBrakeAndRecovery(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	p.BoxFilterMinCutoff = 0
	p.ThrottleMaxAccelPerSec = 0

	// 远距 3m 目标，纯视觉期望满油门 45
	farBox := Box{X: 300, Y: 100, W: 60, H: 150, Score: 0.9}

	t.Run("sonar_slow_stop_hysteresis_and_drop_hold", func(t *testing.T) {
		tr := NewTracker(p)
		t0 := time.Unix(100, 0)

		// 950mm：不减速，满油门
		cmd, dec := tr.UpdateWithSensors(t0, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: true, SonarMM: 950, SonarDegValid: true, SonarDeg: 90})
		if dec.State != "TRACK" || cmd.Throttle != p.MaxThrottle {
			t.Fatalf("950mm want full throttle %d, got state=%s th=%d", p.MaxThrottle, dec.State, cmd.Throttle)
		}

		// 700mm：线性减速（50% -> ~23），不阻塞
		t1 := t0.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t1, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: true, SonarMM: 700, SonarDegValid: true, SonarDeg: 90})
		if dec.State != "TRACK" || cmd.Throttle <= 0 || cmd.Throttle >= p.MaxThrottle {
			t.Fatalf("700mm want linearly reduced throttle, got state=%s th=%d", dec.State, cmd.Throttle)
		}
		if math.Abs(dec.EffectiveDistMM-700) > 1 {
			t.Fatalf("700mm EffectiveDistMM=%.1f, want 700", dec.EffectiveDistMM)
		}

		// 500mm：软刹停 -> BLOCKED:sonar
		t2 := t1.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t2, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: true, SonarMM: 500, SonarDegValid: true, SonarDeg: 90})
		if dec.State != "BLOCKED" || dec.BlockReason != "sonar" || cmd.Throttle != 0 {
			t.Fatalf("500mm want BLOCKED:sonar th=0, got state=%s reason=%q th=%d", dec.State, dec.BlockReason, cmd.Throttle)
		}

		// 滞回区间 620mm（<660mm）：保持 BLOCKED，且 BlockedDuration 累计增长
		t3 := t2.Add(300 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t3, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: true, SonarMM: 620, SonarDegValid: true, SonarDeg: 90})
		if dec.State != "BLOCKED" || cmd.Throttle != 0 || dec.BlockedDuration != 300*time.Millisecond {
			t.Fatalf("620mm hysteresis failed: state=%s th=%d dur=%v", dec.State, cmd.Throttle, dec.BlockedDuration)
		}

		// 近距 620mm 后突然丢回波（0xFFFF）：500ms 内防穿透保持 BLOCKED
		t4 := t3.Add(300 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t4, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: false, SonarMM: 0xFFFF, SonarDegValid: true, SonarDeg: 90})
		if dec.State != "BLOCKED" || dec.BlockReason != "sonar" || cmd.Throttle != 0 {
			t.Fatalf("near drop-echo within 500ms must stay BLOCKED, got state=%s reason=%q th=%d", dec.State, dec.BlockReason, cmd.Throttle)
		}

		// 丢回波满 500ms 后释放
		t5 := t3.Add(550 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t5, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: false, SonarMM: 0xFFFF, SonarDegValid: true, SonarDeg: 90})
		if dec.State != "TRACK" || cmd.Throttle <= 0 {
			t.Fatalf("drop-echo after 500ms should release: state=%s th=%d", dec.State, cmd.Throttle)
		}

		// 重新触发 480mm 刹停，随后回到 660mm 立即滞回恢复
		t6 := t5.Add(100 * time.Millisecond)
		tr.UpdateWithSensors(t6, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: true, SonarMM: 480, SonarDegValid: true, SonarDeg: 90})
		t7 := t6.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t7, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: true, SonarMM: 660, SonarDegValid: true, SonarDeg: 90})
		if dec.State != "TRACK" || cmd.Throttle <= 0 || dec.BlockedDuration != 0 {
			t.Fatalf("660mm should release sonar latch: state=%s th=%d dur=%v", dec.State, cmd.Throttle, dec.BlockedDuration)
		}
	})

	t.Run("sonar_side_angle_ignored_and_ir_blocks_immediately", func(t *testing.T) {
		tr := NewTracker(p)
		t0 := time.Unix(200, 0)

		// 声呐舵机转到侧面 45°（不在 [80°,100°] 正前窗口内）：即使读数 250mm 也不误刹
		cmd, dec := tr.UpdateWithSensors(t0, []Box{farBox}, SensorFeedback{Valid: true, SonarValid: true, SonarMM: 250, SonarDegValid: true, SonarDeg: 45})
		if dec.State != "TRACK" || cmd.Throttle != p.MaxThrottle {
			t.Fatalf("side sonar (45 deg) must not brake forward drive: state=%s th=%d", dec.State, cmd.Throttle)
		}

		// 前向 IR 触发：立即禁前进，且云台继续追踪、底盘仍允许受 MaxSpotTurn 限幅的原地对准
		t1 := t0.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t1, []Box{farBox}, SensorFeedback{Valid: true, IRLeft: true})
		if dec.State != "BLOCKED" || dec.BlockReason != "ir" || cmd.Throttle != 0 {
			t.Fatalf("IR hit must immediately block forward: state=%s reason=%q th=%d", dec.State, dec.BlockReason, cmd.Throttle)
		}

		// IR 释放后 200ms（<400ms 防抖）：仍保持 BLOCKED:ir
		t2 := t1.Add(200 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t2, []Box{farBox}, SensorFeedback{Valid: true})
		if dec.State != "BLOCKED" || dec.BlockReason != "ir" || cmd.Throttle != 0 {
			t.Fatalf("IR debounce <400ms must keep BLOCKED: state=%s th=%d", dec.State, cmd.Throttle)
		}

		// IR 释放满 400ms：恢复 TRACK
		t3 := t1.Add(450 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t3, []Box{farBox}, SensorFeedback{Valid: true})
		if dec.State != "TRACK" || cmd.Throttle <= 0 {
			t.Fatalf("IR debounce >=400ms should resume: state=%s th=%d", dec.State, cmd.Throttle)
		}

		// 固件 FLAG_OBSTACLE：输出 BLOCKED:fw_gate
		t4 := t3.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateWithSensors(t4, []Box{farBox}, SensorFeedback{Valid: true, FWObstacle: true})
		if dec.State != "BLOCKED" || dec.BlockReason != "fw_gate" || cmd.Throttle != 0 {
			t.Fatalf("FWObstacle want BLOCKED:fw_gate, got state=%s reason=%q th=%d", dec.State, dec.BlockReason, cmd.Throttle)
		}
	})
}

func TestAKFirstSteeringAndSpotTurnClamp(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	p.BoxFilterMinCutoff = 0
	p.ThrottleMaxAccelPerSec = 0

	farRight := Box{X: 520, Y: 160, W: 60, H: 150, Score: 0.9}
	akFB := SensorFeedback{Valid: true, HasSteerMode: true, SteerAckermann: true}
	arFB := SensorFeedback{Valid: true, HasSteerMode: true, SteerAckermann: false}

	// AK 模式下推进云台偏角：8°..55° 全程保持 Throttle >= MinMoveThrottle(18) 且 Turn 强力打舵（>=40..90）；
	// 超过 55° 后切零油门原地转，且 Turn 受 MaxSpotTurn(42) 限幅。
	tr := NewTracker(p)
	t0 := time.Unix(300, 0)
	sawStrongAKTurn := false
	sawSpotClamp := false
	for i := 0; i < 30; i++ {
		now := t0.Add(time.Duration(i*100) * time.Millisecond)
		cmd, dec := tr.UpdateWithSensors(now, []Box{farRight}, akFB)
		if dec.YawOffsetDeg >= 18 && dec.YawOffsetDeg < 55 {
			if cmd.Throttle < p.MinMoveThrottle {
				t.Fatalf("AK mid-yaw %.1f° dropped throttle=%d < MinMoveThrottle=%d (would trigger AR fallback)", dec.YawOffsetDeg, cmd.Throttle, p.MinMoveThrottle)
			}
			if cmd.Turn >= 50 {
				sawStrongAKTurn = true
			}
		}
		if dec.YawOffsetDeg >= 55 {
			if cmd.Throttle != 0 {
				t.Fatalf("yaw %.1f° >= 55° must zero throttle, got %d", dec.YawOffsetDeg, cmd.Throttle)
			}
			if cmd.Turn <= 0 || cmd.Turn > p.MaxSpotTurn {
				t.Fatalf("spot turn at yaw %.1f° want in (0,%d], got %d", dec.YawOffsetDeg, p.MaxSpotTurn, cmd.Turn)
			}
			sawSpotClamp = true
		}
	}
	if !sawStrongAKTurn || !sawSpotClamp {
		t.Fatalf("AK steering phases incomplete: strongTurn=%v spotClamp=%v", sawStrongAKTurn, sawSpotClamp)
	}

	// AR 模式遥测：35° 即进入零油门原地转
	trAR := NewTracker(p)
	var arCmd Command
	var arDec Decision
	for i := 0; i < 15; i++ {
		now := t0.Add(time.Duration(i*100) * time.Millisecond)
		arCmd, arDec = trAR.UpdateWithSensors(now, []Box{farRight}, arFB)
		if arDec.YawOffsetDeg >= 36 && arDec.YawOffsetDeg < 50 {
			break
		}
	}
	if arDec.YawOffsetDeg < 35 || arCmd.Throttle != 0 || arCmd.Turn > p.MaxSpotTurn {
		t.Fatalf("AR mode at yaw %.1f° expected turn-only spot clamp, got cmd=%+v", arDec.YawOffsetDeg, arCmd)
	}
}

func TestReacquirePitchUpPolarityAndDualElevationScan(t *testing.T) {
	for _, sign := range []float64{1, -1} {
		name := "PitchSign_pos"
		if sign < 0 {
			name = "PitchSign_neg"
		}
		t.Run(name, func(t *testing.T) {
			p := DefaultParams(640, 480)
			p.ApplyTrackMode(TrackCascade)
			p.PitchSign = sign
			if sign < 0 {
				p.ForwardPitch = 115 // 反向安装时抬头为角度增大（115° 相对 90° 向上 25°）
			}
			tr := NewTracker(p)
			t0 := time.Unix(400, 0)

			// 模拟坐姿起身：目标贴画面上沿（TopClipped=true）且略偏右
			topExit := Box{X: 460, Y: 2, W: 100, H: 200, Score: 0.92}
			var lastSeenCmd Command
			for i := 0; i < 4; i++ {
				lastSeenCmd = tr.Update(t0.Add(time.Duration(i*100)*time.Millisecond), []Box{topExit})
			}
			lostAt := t0.Add(300 * time.Millisecond)
			pitchAtLoss := lastSeenCmd.Pitch

			// 丢目标 0.6s..2.9s（REACQUIRE）：
			//   - 方案 D2 默认车体绝对静止（Throttle==0, Turn==0）
			//   - 云台严格向抬头方向移动（PitchSign=+1 时 pitch 减小；PitchSign=-1 时 pitch 增大），绝不低头或回中！
			var reacCmd Command
			var reacDec Decision
			for i := 6; i <= 25; i++ {
				reacCmd, reacDec = tr.UpdateDebug(lostAt.Add(time.Duration(i*100)*time.Millisecond), nil)
				if reacDec.State != "REACQUIRE" {
					t.Fatalf("at %dms want REACQUIRE, got %s", i*100, reacDec.State)
				}
				if reacCmd.Throttle != 0 || reacCmd.Turn != 0 {
					t.Fatalf("D2 default must keep chassis stationary in REACQUIRE, got %+v", reacCmd)
				}
			}
			if sign > 0 && reacCmd.Pitch >= pitchAtLoss {
				t.Fatalf("PitchSign=+1 top exit must tilt UP (decrease pitch < %d), got %d", pitchAtLoss, reacCmd.Pitch)
			}
			if sign < 0 && reacCmd.Pitch <= pitchAtLoss {
				t.Fatalf("PitchSign=-1 top exit must tilt UP (increase pitch > %d), got %d", pitchAtLoss, reacCmd.Pitch)
			}

			// 满 3.0s 立即进入双仰角 SCAN（不等 10s）：经历高仰角（ForwardPitch-10*sign）与中仰角（ForwardPitch+5*sign），最后回 RETURN
			wantHighPitch := p.ForwardPitch - int(10*sign)
			wantMidPitch := p.ForwardPitch + int(5*sign)
			sawHigh, sawMid, sawReturn := false, false, false
			now := lostAt.Add(3000 * time.Millisecond)
			cmd, dec := tr.UpdateDebug(now, nil)
			if dec.State != "SCAN" {
				t.Fatalf("at 3.0s want immediate SCAN (not 10s wait), got %s", dec.State)
			}
			for i := 0; i < 200; i++ {
				now = now.Add(100 * time.Millisecond)
				cmd, dec = tr.UpdateDebug(now, nil)
				if dec.State == "SCAN" {
					if cmd.Pitch == wantHighPitch {
						sawHigh = true
					}
					if cmd.Pitch == wantMidPitch {
						sawMid = true
					}
				}
				if dec.State == "RETURN" {
					sawReturn = true
					break
				}
			}
			if !sawHigh || !sawMid || !sawReturn {
				t.Fatalf("dual-elevation scan incomplete: high(%d)=%v mid(%d)=%v return=%v", wantHighPitch, sawHigh, wantMidPitch, sawMid, sawReturn)
			}
		})
	}

	// 验证方案 D1 可选开关（-reacquire-turn）：仅在 REACQUIRE 前 1.2s 内朝消失侧限幅原地转，之后自动归零
	t.Run("reacquire_turn_D1_opt_in", func(t *testing.T) {
		p := DefaultParams(640, 480)
		p.ApplyTrackMode(TrackCascade)
		p.ReacquireTurnEnabled = true
		tr := NewTracker(p)
		t0 := time.Unix(500, 0)
		rightTarget := Box{X: 500, Y: 140, W: 80, H: 180, Score: 0.9}
		for i := 0; i < 4; i++ {
			tr.Update(t0.Add(time.Duration(i*100)*time.Millisecond), []Box{rightTarget})
		}
		lostAt := t0.Add(300 * time.Millisecond)
		// 丢目标 800ms（进入 REACQUIRE 300ms <= 1.2s）：向右低速原地转
		cEarly, dEarly := tr.UpdateDebug(lostAt.Add(800*time.Millisecond), nil)
		if dEarly.State != "REACQUIRE" || cEarly.Throttle != 0 || cEarly.Turn <= 0 || cEarly.Turn > 32 {
			t.Fatalf("D1 early REACQUIRE want right turn in (0,32], got state=%s cmd=%+v", dEarly.State, cEarly)
		}
		// 丢目标 2000ms（进入 REACQUIRE 1500ms > 1.2s）：车体转停
		cLate, dLate := tr.UpdateDebug(lostAt.Add(2000*time.Millisecond), nil)
		if dLate.State != "REACQUIRE" || cLate.Throttle != 0 || cLate.Turn != 0 {
			t.Fatalf("D1 after 1.2s must stop chassis turn, got state=%s cmd=%+v", dLate.State, cLate)
		}
	})
}

func TestGesturePauseDisabledByDefaultAndBetterAntiFalsePositive(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	p.BoxFilterMinCutoff = 0
	p.ThrottleMaxAccelPerSec = 0
	if p.GesturePauseEnabled {
		t.Fatal("GesturePauseEnabled must default to false")
	}
	tr := NewTracker(p)
	t0 := time.Unix(600, 0)
	raisedFar := makePoseBox(280, 160, 80, 120, 0.92, 40, true)
	var cmd Command
	var dec Decision
	for i := 0; i < 12; i++ {
		cmd, dec = tr.UpdateDebug(t0.Add(time.Duration(i*100)*time.Millisecond), []Box{raisedFar})
	}
	if tr.Paused() || dec.State == "PAUSED" || cmd.Throttle <= 0 {
		t.Fatalf("default GesturePauseEnabled=false must not lock PAUSED: paused=%v state=%s cmd=%+v", tr.Paused(), dec.State, cmd)
	}

	// 低分巨大背景误检框不得抢赢高分真人框
	fakeGiant := Box{X: 20, Y: 40, W: 240, H: 340, Score: 0.48}
	realPerson := Box{X: 260, Y: 100, W: 120, H: 260, Score: 0.90}
	idx, _, _, ok := pickIndex(p, []Box{fakeGiant, realPerson}, Box{}, Box{}, false)
	if !ok || idx != 1 {
		t.Fatalf("expected high-score real person (idx=1) to beat giant low-score false positive, got idx=%d ok=%v", idx, ok)
	}
}
