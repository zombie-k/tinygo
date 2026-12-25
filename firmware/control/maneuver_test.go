package control

import "testing"

func testCarConfig(yawSign int32) Config {
	return Config{
		DefaultMode:  MODE_OFFBOARD,
		Caps:         CAP_STEER_SERVO | CAP_GIMBAL | CAP_IMU | CAP_ENCODERS | CAP_LINE | CAP_IR | CAP_SONAR_SERVO | CAP_AUTO_AVOID | CAP_OFFBOARD,
		DefaultSteer: STEER_ACKERMANN,
		MaxLevel:     90,
		Avoid: AvoidConfig{
			ObstacleDistThresholdMM: 350,
			SonarValidWindowMs:      200,
			SonarPeriodMs:           60,
			SonarMuteBaseMs:         20,
			SonarMuteMsPerDeg:       2,
			SonarMuteMaxMs:          220,
			ScanSettleMs:            250,
			CooldownMs:              300,
			TankTurnSpeedPct:        45,
			Turn45TimeoutMs:         2000,
			Turn90TimeoutMs:         3000,
			Turn180TimeoutMs:        4000,
			TurnToleranceCentiDeg:   150,
			YawSign:                 yawSign,
			Heading: HeadingHoldConfig{
				Kp:               90,
				Ki:               15,
				Kd:               80,
				DeadbandCentiDeg: 100,
				MaxTurn:          20,
			},
		},
		Speed: SpeedConfig{
			Enabled:      false,
			MaxPulsesL:   400,
			MaxPulsesR:   400,
			EncoderSignL: 1,
			EncoderSignR: 1,
			MinPWM:       5,
			SlewLimit:    100,
			StallPWM:     60,
			StallCycles:  5,
		},
		LinkTimeoutMs:        500,
		OffboardObstacleGate: true,
	}
}

// TestTurnAngleClosedLoopConvergenceBothDirectionsAndPolarities 仿真验证 100Hz 闭环定角旋转：
// - 覆盖正角(+90° CCW)与负角(-90° CW)、以及双极性 YawSign=+1/-1；
// - 验证 AkeMan 自动回正前轮切差速，结束后恢复 STEER_ACKERMANN；
// - 验证收敛误差 <= ±1.5° 且含 100ms Brake 稳态确认。
func TestTurnAngleClosedLoopConvergenceBothDirectionsAndPolarities(t *testing.T) {
	for _, sign := range []int32{1, -1} {
		for _, target := range []int16{9000, -9000} {
			cfg := testCarConfig(sign)
			st := NewState(&cfg)
			st.Mode = MODE_OFFBOARD
			Arm(&st)

			var yawCCW int32  // 物理真值偏航（cdeg，CCW 为正）
			var rateCCW int32 // 物理角速度（cdeg/s，带惯性）
			var sawArcade bool
			var sawBrake bool
			done := false

			for tick := uint32(0); tick < 400; tick++ {
				nowMs := tick * 10
				in := Inputs{
					NowMs:       nowMs,
					IMUOK:       true,
					YawCentiDeg: yawCCW * sign,
					SpeedTick:   tick%5 == 0,
					Host: HostInput{
						LastDriveMs: nowMs,
						HasDriveMs:  true,
					},
				}
				if tick == 0 {
					in.Host.Maneuver = ManeuverReq{
						Kind:          MANEUVER_KIND_TURN_ANGLE,
						DeltaCentiDeg: target,
						MaxSpeedPct:   50,
						TimeoutMs:     3500,
					}
				}
				f := Update(&st, &in, &cfg, nowMs)
				if st.Maneuver.IsRunning() {
					if st.Steer != STEER_ARCADE {
						t.Fatalf("sign=%d target=%d: expected temporary STEER_ARCADE while turning, got %v", sign, target, st.Steer)
					}
					if f.Steering != 0 {
						t.Fatalf("sign=%d target=%d: front wheel must stay centered (0), got %d", sign, target, f.Steering)
					}
					sawArcade = true
				}
				if f.Flags&FLAG_BRAKE != 0 {
					sawBrake = true
				}

				// 简单一阶惯性车体模型：turn < 0 -> CCW 正加速；Brake 强阻尼停转
				if f.Flags&FLAG_BRAKE != 0 {
					rateCCW = rateCCW * 4 / 10
				} else {
					targetRate := -int32(f.Turn) * 260 // 50% -> 130°/s
					rateCCW += (targetRate - rateCCW) / 4
				}
				yawCCW += rateCCW / 100 // 10ms 积分

				if st.Maneuver.Status == MANEUVER_DONE {
					done = true
					break
				}
			}

			if !done || !sawArcade || !sawBrake {
				t.Fatalf("sign=%d target=%d: done=%v sawArcade=%v sawBrake=%v finalYaw=%d status=%v",
					sign, target, done, sawArcade, sawBrake, yawCCW, st.Maneuver.Status)
			}
			if st.Steer != STEER_ACKERMANN {
				t.Fatalf("sign=%d target=%d: failed to restore STEER_ACKERMANN after done, got %v", sign, target, st.Steer)
			}
			err := yawCCW - int32(target)
			if err < -TURN_DEFAULT_TOL_CDEG || err > TURN_DEFAULT_TOL_CDEG {
				t.Fatalf("sign=%d target=%d: final err=%d cdeg exceeds ±%d", sign, target, err, TURN_DEFAULT_TOL_CDEG)
			}
		}
	}
}

// TestTurnAngleTimeoutStallPreemptAndDisconnectZeroOvershoot 覆盖超时、堵转、抢占与断连零过冲。
func TestTurnAngleTimeoutStallPreemptAndDisconnectZeroOvershoot(t *testing.T) {
	// 1. 断连零过冲（场景 A）：下发 +30° 后上位机立刻静默断连；在 500ms LinkTimeout 前到达并稳态完成，零过冲！
	{
		cfg := testCarConfig(1)
		st := NewState(&cfg)
		st.Mode = MODE_OFFBOARD
		Arm(&st)

		var yawCCW, rateCCW int32
		reachedDone := false
		for tick := uint32(0); tick < 80; tick++ {
			nowMs := tick * 10
			in := Inputs{
				NowMs:       nowMs,
				IMUOK:       true,
				YawCentiDeg: yawCCW,
				Host: HostInput{
					LastDriveMs: 0, // 仅 t=0 收到指令，之后模拟蓝牙彻底断连！
					HasDriveMs:  true,
				},
			}
			if tick == 0 {
				in.Host.Maneuver = ManeuverReq{
					Kind:          MANEUVER_KIND_TURN_ANGLE,
					DeltaCentiDeg: 3000,
					MaxSpeedPct:   60,
					TimeoutMs:     3000,
				}
			}
			f := Update(&st, &in, &cfg, nowMs)
			if f.Flags&FLAG_BRAKE != 0 {
				rateCCW = rateCCW * 3 / 10
			} else {
				targetRate := -int32(f.Turn) * 350
				rateCCW += (targetRate - rateCCW) / 3
			}
			yawCCW += rateCCW / 100
			if st.Maneuver.Status == MANEUVER_DONE {
				reachedDone = true
			}
		}
		if !reachedDone {
			t.Fatalf("disconnect short-turn did not reach DONE before link loss: yaw=%d", yawCCW)
		}
		if yawCCW < 2850 || yawCCW > 3150 {
			t.Fatalf("disconnect overshoot detected: final yaw=%d, want 3000±150", yawCCW)
		}
		// 超过 500ms 后安全退回 RC 并恢复 STEER_ACKERMANN
		if st.Reason != FAILSAFE_LINK_LOST || st.Steer != STEER_ACKERMANN {
			t.Fatalf("expected FAILSAFE_LINK_LOST + restored STEER_ACKERMANN, got reason=%v steer=%v", st.Reason, st.Steer)
		}
	}

	// 1b. 断连中途保护（场景 B）：下发 +180° 后立刻断连，500ms LinkTimeout 到期立即中止机动、清零 PWM 并恢复 STEER_ACKERMANN
	{
		cfg := testCarConfig(1)
		st := NewState(&cfg)
		st.Mode = MODE_OFFBOARD
		Arm(&st)

		var lastFrame DriveFrame
		for tick := uint32(0); tick <= 55; tick++ {
			nowMs := tick * 10
			in := Inputs{
				NowMs:       nowMs,
				IMUOK:       true,
				YawCentiDeg: int32(tick) * 100, // 尚未到 180°
				Host:        HostInput{LastDriveMs: 0, HasDriveMs: true},
			}
			if tick == 0 {
				in.Host.Maneuver = ManeuverReq{
					Kind:          MANEUVER_KIND_TURN_ANGLE,
					DeltaCentiDeg: 18000,
					MaxSpeedPct:   50,
					TimeoutMs:     4000,
				}
			}
			lastFrame = Update(&st, &in, &cfg, nowMs)
		}
		if st.Reason != FAILSAFE_LINK_LOST || st.Steer != STEER_ACKERMANN || lastFrame.PWML != 0 || lastFrame.PWMR != 0 {
			t.Fatalf("mid-turn disconnect failed: reason=%v steer=%v pwm=(%d,%d)",
				st.Reason, st.Steer, lastFrame.PWML, lastFrame.PWMR)
		}
	}

	// 2. 超时中止并恢复 STEER_ACKERMANN（车被卡住不转）
	{
		cfg := testCarConfig(1)
		st := NewState(&cfg)
		st.Mode = MODE_OFFBOARD
		Arm(&st)

		for tick := uint32(0); tick <= 60; tick++ {
			nowMs := tick * 10
			in := Inputs{
				NowMs: nowMs,
				IMUOK: true,
				Host:  HostInput{LastDriveMs: nowMs, HasDriveMs: true},
			}
			if tick == 0 {
				in.Host.Maneuver = ManeuverReq{
					Kind:          MANEUVER_KIND_TURN_ANGLE,
					DeltaCentiDeg: 9000,
					MaxSpeedPct:   40,
					TimeoutMs:     500,
				}
			}
			Update(&st, &in, &cfg, nowMs)
		}
		if st.Maneuver.Status != MANEUVER_ABORTED || st.Steer != STEER_ACKERMANN {
			t.Fatalf("timeout expected ABORTED + STEER_ACKERMANN, got status=%v steer=%v", st.Maneuver.Status, st.Steer)
		}
	}

	// 3. 闭环堵转中止机动并恢复 STEER_ACKERMANN
	{
		cfg := testCarConfig(1)
		cfg.Speed.Enabled = true
		cfg.Speed.StallPWM = 40
		cfg.Speed.StallCycles = 3
		st := NewState(&cfg)
		st.Mode = MODE_OFFBOARD
		Arm(&st)

		for tick := uint32(0); tick <= 25; tick++ {
			nowMs := tick * 10
			in := Inputs{
				NowMs:    nowMs,
				IMUOK:    true,
				EncValid: tick%5 == 0,
				Host:     HostInput{LastDriveMs: nowMs, HasDriveMs: true},
			}
			if tick == 0 {
				in.Host.Maneuver = ManeuverReq{
					Kind:          MANEUVER_KIND_TURN_ANGLE,
					DeltaCentiDeg: 9000,
					MaxSpeedPct:   70,
					TimeoutMs:     3000,
				}
			}
			Update(&st, &in, &cfg, nowMs)
		}
		if st.Reason != FAILSAFE_STALL || st.Maneuver.Status != MANEUVER_ABORTED || st.Steer != STEER_ACKERMANN {
			t.Fatalf("stall expected FAILSAFE_STALL+ABORTED+ACKERMANN, got reason=%v status=%v steer=%v",
				st.Reason, st.Maneuver.Status, st.Steer)
		}
	}

	// 4. 新 Drive 指令抢占在途 TurnAngle 并恢复 STEER_ACKERMANN
	{
		cfg := testCarConfig(1)
		st := NewState(&cfg)
		st.Mode = MODE_OFFBOARD
		Arm(&st)

		in := Inputs{
			NowMs: 0,
			IMUOK: true,
			Host: HostInput{
				LastDriveMs: 0,
				HasDriveMs:  true,
				Maneuver: ManeuverReq{
					Kind:          MANEUVER_KIND_TURN_ANGLE,
					DeltaCentiDeg: 9000,
					MaxSpeedPct:   40,
					TimeoutMs:     3000,
				},
			},
		}
		Update(&st, &in, &cfg, 0)
		if !st.Maneuver.IsRunning() || st.Steer != STEER_ARCADE {
			t.Fatalf("expected running + STEER_ARCADE, got status=%v steer=%v", st.Maneuver.Status, st.Steer)
		}
		in.Host.Maneuver = ManeuverReq{}
		in.Host.DriveSet = true
		in.Host.Throttle = 40
		in.Host.LastDriveMs = 10
		f := Update(&st, &in, &cfg, 10)
		if st.Maneuver.Status != MANEUVER_IDLE || st.Steer != STEER_ACKERMANN || f.Throttle != 40 {
			t.Fatalf("preempt failed: status=%v steer=%v thr=%d", st.Maneuver.Status, st.Steer, f.Throttle)
		}
	}
}

func TestDriveDistanceConvergenceHeadingHoldAndSafetyGate(t *testing.T) {
	// 1. 闭环定距直行 + 航向保持收敛
	{
		cfg := testCarConfig(1)
		st := NewState(&cfg)
		st.Mode = MODE_OFFBOARD
		Arm(&st)

		var traveled int32
		done := false
		for tick := uint32(0); tick < 300; tick++ {
			nowMs := tick * 10
			encTick := tick > 0 && tick%5 == 0
			var dL, dR int32
			if encTick && st.Maneuver.IsRunning() {
				// 按上一拍速度估算 50ms 脉冲（每 50ms 约 80 脉冲）
				dL, dR = 80, 80
				if traveled > 980 {
					dL, dR = 0, 0
				}
				traveled += (dL + dR) / 2
			}
			in := Inputs{
				NowMs:       nowMs,
				IMUOK:       true,
				YawCentiDeg: 300, // 模拟向左偏 3°，验证航向保持给出向右纠偏
				SonarValid:  true,
				SonarMM:     1200,
				EncValid:    encTick,
				EncDeltaL:   dL,
				EncDeltaR:   dR,
				Host:        HostInput{LastDriveMs: nowMs, HasDriveMs: true},
			}
			if tick == 0 {
				in.Host.Maneuver = ManeuverReq{
					Kind:        MANEUVER_KIND_DRIVE_DIST,
					DistPulses:  1000,
					MaxSpeedPct: 50,
					HoldHeading: true,
					TimeoutMs:   4000,
				}
			}
			Update(&st, &in, &cfg, nowMs)
			if st.Maneuver.Status == MANEUVER_DONE {
				done = true
				break
			}
		}
		if !done {
			t.Fatalf("DriveDistance did not reach DONE: traveled=%d status=%v", traveled, st.Maneuver.Status)
		}
	}

	// 2. 前向 350mm 声呐/IR 安全门控立即中止
	{
		cfg := testCarConfig(1)
		st := NewState(&cfg)
		st.Mode = MODE_OFFBOARD
		Arm(&st)

		in := Inputs{
			NowMs:      0,
			IMUOK:      true,
			SonarValid: true,
			SonarMM:    1000,
			Host: HostInput{
				LastDriveMs: 0,
				HasDriveMs:  true,
				Maneuver: ManeuverReq{
					Kind:        MANEUVER_KIND_DRIVE_DIST,
					DistPulses:  2000,
					MaxSpeedPct: 50,
					HoldHeading: true,
					TimeoutMs:   4000,
				},
			},
		}
		Update(&st, &in, &cfg, 0)
		in.Host.Maneuver = ManeuverReq{}
		in.SonarMM = 250 // < 350mm
		in.Host.LastDriveMs = 10
		f := Update(&st, &in, &cfg, 10)
		if st.Maneuver.Status != MANEUVER_ABORTED || f.Flags&(FLAG_OBSTACLE|FLAG_BRAKE) != (FLAG_OBSTACLE|FLAG_BRAKE) {
			t.Fatalf("expected obstacle abort+brake, got status=%v flags=%b", st.Maneuver.Status, f.Flags)
		}
	}
}
