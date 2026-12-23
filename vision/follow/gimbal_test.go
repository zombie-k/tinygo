package follow

import (
	"testing"
	"time"
)

func TestNormalizeAndApplyTrackMode(t *testing.T) {
	cases := []struct {
		raw      string
		want     TrackMode
		wantYaw  bool
		wantChas bool
		wantErr  bool
	}{
		{"", TrackChassis, false, true, false},
		{"chassis", TrackChassis, false, true, false},
		{"gimbal", TrackGimbal, true, false, false},
		{"pan-tilt", TrackGimbal, true, false, false},
		{"cascade", TrackCascade, true, true, false},
		{"2d-follow", TrackCascade, true, true, false},
		{"invalid", "", false, false, true},
	}
	for _, tc := range cases {
		m, err := NormalizeTrackMode(tc.raw)
		if (err != nil) != tc.wantErr {
			t.Fatalf("NormalizeTrackMode(%q) err=%v wantErr=%v", tc.raw, err, tc.wantErr)
		}
		if tc.wantErr {
			continue
		}
		if m != tc.want {
			t.Fatalf("NormalizeTrackMode(%q) = %q, want %q", tc.raw, m, tc.want)
		}
		p := DefaultParams(640, 480)
		p.ApplyTrackMode(m)
		if p.YawEnabled != tc.wantYaw || p.ChassisFollowEnabled != tc.wantChas || p.TrackMode() != m {
			t.Fatalf("ApplyTrackMode(%q) got yaw=%v chas=%v mode=%q", m, p.YawEnabled, p.ChassisFollowEnabled, p.TrackMode())
		}
	}
}

func TestPureGimbalModeTracksBothAxesWithZeroChassis(t *testing.T) {
	p := DefaultFaceParams(640, 480)
	p.ApplyTrackMode(TrackGimbal)
	tr := NewTracker(p)
	t0 := time.Unix(0, 0)

	// 人脸在画面右上方：俯仰应抬头（Pitch 减小），水平应右转（Yaw 增大），底盘油门与转向必须始终为 0。
	topRightFace := Box{X: 460, Y: 60, W: 60, H: 60, Score: 0.92}
	var lastCmd Command
	var lastDec Decision
	for i := 0; i < 15; i++ {
		lastCmd, lastDec = tr.UpdateDebug(t0.Add(time.Duration(i*50)*time.Millisecond), []Box{topRightFace})
		if lastCmd.Throttle != 0 || lastCmd.Turn != 0 {
			t.Fatalf("step %d pure gimbal leaked chassis command: %+v", i, lastCmd)
		}
		if !lastCmd.PitchSet || !lastCmd.YawSet {
			t.Fatalf("step %d missing PitchSet/YawSet: %+v", i, lastCmd)
		}
		if lastCmd.Yaw < p.MinYaw || lastCmd.Yaw > p.MaxYaw {
			t.Fatalf("yaw %d outside [%d,%d]", lastCmd.Yaw, p.MinYaw, p.MaxYaw)
		}
	}
	if lastCmd.Pitch >= p.ForwardPitch {
		t.Fatalf("expected pitch to tilt up (<%d), got %d", p.ForwardPitch, lastCmd.Pitch)
	}
	if lastCmd.Yaw <= p.ForwardYaw {
		t.Fatalf("expected yaw to pan right (>%d), got %d", p.ForwardYaw, lastCmd.Yaw)
	}
	if lastDec.Mode != TrackGimbal || lastDec.YawOffsetDeg <= 0 {
		t.Fatalf("unexpected gimbal decision: %+v", lastDec)
	}

	// 验证 YawSign = -1（反向安装水平舵机）时，目标在右侧应使舵机角度减小，但 YawOffsetDeg 仍为正（右偏）。
	pInv := p
	pInv.YawSign = -1
	trInv := NewTracker(pInv)
	cmdInv, decInv := trInv.UpdateDebug(t0, []Box{topRightFace})
	if cmdInv.Yaw >= pInv.ForwardYaw || decInv.YawOffsetDeg <= 0 {
		t.Fatalf("YawSign=-1 mismatch: cmd=%+v dec=%+v", cmdInv, decInv)
	}
}

func TestCascadeModeOuterLoopAndLargeYawSafety(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	p.BoxFilterMinCutoff = 0 // 关闭框滤波以便精确检验串级各阶段门槛
	tr := NewTracker(p)
	t0 := time.Unix(0, 0)

	// 目标一直在画面右侧远处（cx=520, h=0.18*480 -> 期望满油门 25）。
	// 随时间推进，云台水平轴按 50°/s 向右转：
	//   - 前期偏角 < 8°：底盘 Turn == 0（小幅转头不惊动底盘）
	//   - 中期偏角 10°..30°：底盘 Turn > 0 追随回正，油门按 cos 衰减
	//   - 后期偏角 >= 35°：安全策略触发 Turn-Only，油门强制归 0 先原地转正！
	farRight := Box{X: 500, Y: 180, W: 40, H: 0.18 * 480, Score: 0.9}

	// 第 1 帧（dt=0，YawStep=3° -> yaw=93°，偏角 3° < 8° 死区）：底盘转向必须为 0
	cmd0, dec0 := tr.UpdateDebug(t0, []Box{farRight})
	if cmd0.Turn != 0 || dec0.YawOffsetDeg <= 0 || dec0.YawOffsetDeg >= p.ChassisYawDeadzoneDeg {
		t.Fatalf("small yaw offset should keep chassis turn=0: cmd=%+v yawOff=%.1f", cmd0, dec0.YawOffsetDeg)
	}

	// 推进到约 700ms（偏角约 18°）：底盘必须开始向右转（Turn > 0），且油门受 cos 衰减低于 25
	var midCmd Command
	var midDec Decision
	for i := 1; i <= 7; i++ {
		midCmd, midDec = tr.UpdateDebug(t0.Add(time.Duration(i*100)*time.Millisecond), []Box{farRight})
	}
	if midDec.YawOffsetDeg < 15 || midDec.YawOffsetDeg >= p.ChassisTurnOnlyYawDeg {
		t.Fatalf("mid yawOffset=%.1f not in [15,35)", midDec.YawOffsetDeg)
	}
	if midCmd.Turn <= 0 {
		t.Fatalf("expected outer loop chassis turn > 0 at yawOff=%.1f, got %d", midDec.YawOffsetDeg, midCmd.Turn)
	}
	if midCmd.Throttle <= 0 || midCmd.Throttle >= p.MaxThrottle {
		t.Fatalf("expected cosine-attenuated throttle in (0,%d) at yawOff=%.1f, got %d", p.MaxThrottle, midDec.YawOffsetDeg, midCmd.Throttle)
	}

	// 继续推进到 1700ms（偏角 >= 35°）：必须触发 Turn-Only 安全策略，Throttle 立即归 0，Turn 保持 > 0
	var largeCmd Command
	var largeDec Decision
	for i := 8; i <= 17; i++ {
		largeCmd, largeDec = tr.UpdateDebug(t0.Add(time.Duration(i*100)*time.Millisecond), []Box{farRight})
	}
	if largeDec.YawOffsetDeg < p.ChassisTurnOnlyYawDeg {
		t.Fatalf("expected yawOffset >= %.1f, got %.1f", p.ChassisTurnOnlyYawDeg, largeDec.YawOffsetDeg)
	}
	if largeCmd.Throttle != 0 || largeCmd.Turn <= 0 {
		t.Fatalf("large yaw safety violated (want turn-only throttle=0, turn>0): cmd=%+v yawOff=%.1f", largeCmd, largeDec.YawOffsetDeg)
	}
}

func TestGimbalReturnsBothPitchAndYawWhenTargetLost(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	p.ReacquireDuration = 0 // 测试纯 HOLD -> RETURN 兼容回退路径（REACQUIRE + 双仰角 SCAN 见 p0_test.go）
	p.ScanInterval = 0
	tr := NewTracker(p)
	t0 := time.Unix(0, 0)

	// 先让 Pitch 和 Yaw 都离开初始居中角
	topRight := Box{X: 500, Y: 20, W: 60, H: 120, Score: 0.9}
	var seenCmd Command
	for i := 0; i < 6; i++ {
		seenCmd = tr.Update(t0.Add(time.Duration(i*100)*time.Millisecond), []Box{topRight})
	}
	if seenCmd.Pitch == p.ForwardPitch || seenCmd.Yaw == p.ForwardYaw {
		t.Fatalf("expected both axes away from center (%d,%d), got %+v", p.ForwardPitch, p.ForwardYaw, seenCmd)
	}

	lastSeenAt := t0.Add(500 * time.Millisecond)
	// 丢目标 700ms（在 LostAfter 500ms ~ LostAfter+PitchHold 1000ms 之间）：车停，双轴云台保持最后角度
	holdCmd, holdDec := tr.UpdateDebug(lastSeenAt.Add(700*time.Millisecond), nil)
	if holdDec.State != "HOLD" || holdCmd.Throttle != 0 || holdCmd.Turn != 0 ||
		holdCmd.Pitch != seenCmd.Pitch || holdCmd.Yaw != seenCmd.Yaw {
		t.Fatalf("hold mismatch: cmd=%+v dec=%+v want pitch=%d yaw=%d", holdCmd, holdDec, seenCmd.Pitch, seenCmd.Yaw)
	}

	// 丢目标超过 1000ms：进入 RETURN，Pitch 和 Yaw 同步平滑回中
	var retCmd Command
	var retDec Decision
	for i := 11; i <= 30; i++ {
		retCmd, retDec = tr.UpdateDebug(lastSeenAt.Add(time.Duration(i*100)*time.Millisecond), nil)
	}
	if retDec.State != "RETURN" || retCmd.Pitch != p.ForwardPitch || retCmd.Yaw != p.ForwardYaw {
		t.Fatalf("expected both axes returned to (%d,%d): cmd=%+v dec=%+v", p.ForwardPitch, p.ForwardYaw, retCmd, retDec)
	}
}

// TestGimbalClosedLoopStabilityWithDelay 模拟真实窄视场 USB 摄像头（VFOV=33.1°, HFOV=44°）+
// 200ms 端到端链路延迟 + 1° 整数协议量化下，30fps 与 10fps 闭环阶跃响应均无反复横跳且快速收敛。
func TestGimbalClosedLoopStabilityWithDelay(t *testing.T) {
	for _, tc := range []struct {
		name    string
		dtMs    int
		delayMs int
	}{
		{"30fps_200ms_delay", 33, 200},
		{"10fps_200ms_delay", 100, 200},
		{"30fps_300ms_delay", 33, 300},
	} {
		t.Run(tc.name, func(t *testing.T) {
			p := DefaultFaceParams(640, 480)
			p.ApplyTrackMode(TrackGimbal)
			tr := NewTracker(p)

			const (
				hfovHalf    = 22.0 // VFOV=33.1° 在 4:3 下约 HFOV=44°
				vfovHalf    = 16.55
				targetYaw   = 15.0 // 目标位于右偏 15°
				targetPitch = 10.0 // 目标位于下偏 10°
			)
			delaySteps := tc.delayMs / tc.dtMs
			if delaySteps < 1 {
				delaySteps = 1
			}
			// 延迟队列：保存历史下发的整数云台命令（模拟相机采集 + 推理 + 串口 + 舵机响应延迟）
			initYaw := float64(p.ForwardYaw)
			initPitch := float64(p.ForwardPitch)
			yawPipe := make([]float64, delaySteps)
			pitchPipe := make([]float64, delaySteps)
			for i := range yawPipe {
				yawPipe[i] = initYaw
				pitchPipe[i] = initPitch
			}

			t0 := time.Unix(0, 0)
			totalSteps := 4000 / tc.dtMs // 模拟 4 秒
			var maxYawOvershoot, maxPitchOvershoot float64
			var lastCmd Command
			lateChanges := 0

			for step := 0; step < totalSteps; step++ {
				now := t0.Add(time.Duration(step*tc.dtMs) * time.Millisecond)
				physYaw := yawPipe[0]
				physPitch := pitchPipe[0]

				// 目标在当前相机画面中的归一化误差
				hErr := (targetYaw - (physYaw - initYaw)) / hfovHalf
				vErr := (targetPitch - (physPitch - initPitch)) / vfovHalf
				cx := 320.0 + hErr*320.0
				cy := 240.0 + vErr*240.0
				box := Box{X: cx - 35, Y: cy - 35, W: 70, H: 70, Score: 0.92}

				cmd := tr.Update(now, []Box{box})
				// 推进延迟队列
				copy(yawPipe, yawPipe[1:])
				copy(pitchPipe, pitchPipe[1:])
				yawPipe[len(yawPipe)-1] = float64(cmd.Yaw)
				pitchPipe[len(pitchPipe)-1] = float64(cmd.Pitch)

				if ov := (float64(cmd.Yaw) - initYaw) - targetYaw; ov > maxYawOvershoot {
					maxYawOvershoot = ov
				}
				if ov := (float64(cmd.Pitch) - initPitch) - targetPitch; ov > maxPitchOvershoot {
					maxPitchOvershoot = ov
				}
				// 2.5s 后应已稳态锁死，不应再反复横跳
				if step*tc.dtMs >= 2500 && step > 0 {
					if cmd.Yaw != lastCmd.Yaw || cmd.Pitch != lastCmd.Pitch {
						lateChanges++
					}
				}
				lastCmd = cmd
			}

			finalYawErr := (float64(lastCmd.Yaw) - initYaw) - targetYaw
			finalPitchErr := (float64(lastCmd.Pitch) - initPitch) - targetPitch
			if finalYawErr < -2.5 || finalYawErr > 2.5 {
				t.Fatalf("final yaw did not converge: cmd.Yaw=%d (err=%.1f°)", lastCmd.Yaw, finalYawErr)
			}
			if finalPitchErr < -2.0 || finalPitchErr > 2.0 {
				t.Fatalf("final pitch did not converge: cmd.Pitch=%d (err=%.1f°)", lastCmd.Pitch, finalPitchErr)
			}
			if maxYawOvershoot > 2.5 || maxPitchOvershoot > 2.5 {
				t.Fatalf("excessive overshoot (hunting risk): yawOv=%.1f° pitchOv=%.1f°", maxYawOvershoot, maxPitchOvershoot)
			}
			if lateChanges > 0 {
				t.Fatalf("limit-cycle oscillation after 2.5s: %d angle changes (final yaw=%d pitch=%d)", lateChanges, lastCmd.Yaw, lastCmd.Pitch)
			}
		})
	}
}

func TestGimbalDerivativeDampingBrakesApproach(t *testing.T) {
	pNoD := DefaultFaceParams(640, 480)
	pNoD.ApplyTrackMode(TrackGimbal)
	pNoD.BoxFilterMinCutoff = 0
	pNoD.YawKd = 0

	pWithD := pNoD
	pWithD.YawKd = 5.0

	trNoD := NewTracker(pNoD)
	trWithD := NewTracker(pWithD)
	t0 := time.Unix(0, 0)

	// 第 1 帧目标在右侧较远（err=+0.5），第 2 帧 50ms 后快速逼近中心（err=+0.2）
	b1 := Box{X: 480 - 30, Y: 210, W: 60, H: 60, Score: 0.9}
	b2 := Box{X: 384 - 30, Y: 210, W: 60, H: 60, Score: 0.9}
	trNoD.Update(t0, []Box{b1})
	trWithD.Update(t0, []Box{b1})

	trNoD.Update(t0.Add(50*time.Millisecond), []Box{b2})
	trWithD.Update(t0.Add(50*time.Millisecond), []Box{b2})

	if trWithD.yaw.angleF >= trNoD.yaw.angleF {
		t.Fatalf("expected YawKd to brake approach: withD=%.3f >= noD=%.3f", trWithD.yaw.angleF, trNoD.yaw.angleF)
	}
}

func TestTrackerUpdateParamsPreservesLockAndGimbal(t *testing.T) {
	p := DefaultFaceParams(640, 480)
	p.ApplyTrackMode(TrackGimbal)
	p.BoxFilterMinCutoff = 0
	tr := NewTracker(p)
	t0 := time.Unix(0, 0)

	// 连续几帧追踪偏右下方目标，让云台离开 90° 中位并建立目标锁定
	b := Box{X: 460, Y: 320, W: 60, H: 60, Score: 0.9}
	for i := 0; i < 4; i++ {
		tr.UpdateDebug(t0.Add(time.Duration(i*50)*time.Millisecond), []Box{b})
	}
	yawBefore := tr.yaw.angleF
	pitchBefore := tr.pitch.angleF
	if yawBefore == float64(p.ForwardYaw) || pitchBefore == float64(p.ForwardPitch) {
		t.Fatalf("expected gimbal to move off center before tuning: yaw=%.2f pitch=%.2f", yawBefore, pitchBefore)
	}

	// 热更新增益参数，不得重置云台角度或丢失目标锁定
	p.YawGain = 80
	p.PitchGain = 60
	tr.UpdateParams(p)
	if tr.yaw.angleF != yawBefore || tr.pitch.angleF != pitchBefore {
		t.Fatalf("UpdateParams reset gimbal: before=(%.2f,%.2f) after=(%.2f,%.2f)", yawBefore, pitchBefore, tr.yaw.angleF, tr.pitch.angleF)
	}
	_, dec := tr.UpdateDebug(t0.Add(200*time.Millisecond), []Box{b})
	if !dec.TrackLocked {
		t.Fatal("expected target lock to be preserved across UpdateParams")
	}
}
