// 顶层 10ms 控制主入口：安全状态机 -> 按键与模式仲裁 -> 模式步进 -> ApplySafety -> 50ms 速度/斜坡环 -> 云台平滑。
package control

// PS2 全部 16 个按键位掩码（控制层与运行时唯一权威键位定义）。
const (
	BTN_SELECT    uint16 = 0x0001 // 急停（电平触发，最高优先级）
	BTN_L3        uint16 = 0x0002
	BTN_R3        uint16 = 0x0004
	BTN_START     uint16 = 0x0008 // 武装/撤防（边沿触发，Offboard 下忽略）
	BTN_PAD_UP    uint16 = 0x0010 // 云台抬头
	BTN_PAD_RIGHT uint16 = 0x0020 // 云台右转
	BTN_PAD_DOWN  uint16 = 0x0040 // 云台低头
	BTN_PAD_LEFT  uint16 = 0x0080 // 云台左转
	BTN_L2        uint16 = 0x0100 // 切循迹（需 CAP_LINE）
	BTN_R2        uint16 = 0x0200 // RC 静止切换阿克曼/差速（需 CAP_STEER_SERVO）
	BTN_L1        uint16 = 0x0400 // 切手动 RC
	BTN_R1        uint16 = 0x0800 // 切自动避障（需 CAP_AUTO_AVOID）
	BTN_TRIANGLE  uint16 = 0x1000 // 速度档 +10
	BTN_CIRCLE    uint16 = 0x2000 // RC(!Failsafe) 外设舵机回中
	BTN_CROSS     uint16 = 0x4000 // 速度档 -10
	BTN_SQUARE    uint16 = 0x8000 // 速度档归零

	BTN_DPAD_MASK uint16 = BTN_PAD_UP | BTN_PAD_DOWN | BTN_PAD_LEFT | BTN_PAD_RIGHT
)

// AllPS2Buttons 供 runtime/ps2_runner.go 统一采样全部 16 个按键。
var AllPS2Buttons = [16]uint16{
	BTN_SELECT, BTN_L3, BTN_R3, BTN_START,
	BTN_PAD_UP, BTN_PAD_RIGHT, BTN_PAD_DOWN, BTN_PAD_LEFT,
	BTN_L2, BTN_R2, BTN_L1, BTN_R1,
	BTN_TRIANGLE, BTN_CIRCLE, BTN_CROSS, BTN_SQUARE,
}

const LEVEL_STEP int16 = 10

// Update 是主机测试与默认能力的 10ms 控制器入口。
func Update(st *State, in *Inputs, cfg *Config, nowMs uint32) DriveFrame {
	return UpdateWithCaps(st, in, cfg, cfg.Caps, nowMs)
}

// UpdateWithCaps 按编译期常量 caps 推进一个 10ms 控制拍，触发 TinyGo/LLVM 常量折叠与真 DCE。
func UpdateWithCaps(st *State, in *Inputs, cfg *Config, caps Caps, nowMs uint32) DriveFrame {
	prevMode := st.Mode
	prevFailsafe, prevReason := st.Failsafe, st.Reason
	UpdateSafety(st, in, cfg, nowMs)

	st.IMUOK = caps&CAP_IMU != 0 && in.IMUOK

	if caps&CAP_LINE != 0 {
		st.Line.Active = lineSensorActive(in.Line)
	} else {
		st.Line.Active = false
	}

	stopped, centerPeriph := false, false
	if in.PS2.Present {
		stopped, centerPeriph = handleButtons(st, in, cfg, caps, nowMs)
	}

	var f DriveFrame
	switch st.Mode {
	case MODE_AUTO_LINE:
		if caps&CAP_LINE != 0 {
			f = updateLine(st, in, cfg, caps, nowMs)
		} else {
			setModeCaps(st, caps, MODE_RC, nowMs)
			f = updateManual(st, in, cfg, caps)
		}
	case MODE_AUTO_AVOID:
		if caps&CAP_AUTO_AVOID != 0 {
			f = updateAuto(st, in, cfg, caps, nowMs)
		} else {
			setModeCaps(st, caps, MODE_RC, nowMs)
			f = updateManual(st, in, cfg, caps)
		}
	case MODE_OFFBOARD:
		if caps&CAP_OFFBOARD != 0 {
			f = updateLink(st, in, cfg, caps, nowMs)
		} else {
			setModeCaps(st, caps, MODE_RC, nowMs)
			f = updateManual(st, in, cfg, caps)
		}
	case MODE_RC:
		f = updateManual(st, in, cfg, caps)
	default:
		setModeCaps(st, caps, MODE_RC, nowMs)
		f = updateManual(st, in, cfg, caps)
	}

	f.Mode = st.Mode
	if st.Mode != prevMode {
		f.Flags |= FLAG_MODE_CHANGED
	}
	if stopped {
		f.Flags |= FLAG_STOPPED
	}
	if centerPeriph {
		f.Flags |= FLAG_CENTER_PERIPH
		f.SonarAngle = SONAR_CENTER_DEG
	}

	// 最终安全门控：未武装/故障时清零运动输出。
	f = ApplySafety(st, f)

	// 速度环与 50ms 固定斜坡节拍：开环与闭环统一仅在 50ms 节拍（SpeedTick || EncValid）推进。
	st.Speed.SetTarget(f.Left, f.Right)
	speedTick := in.SpeedTick || in.EncValid
	if st.Speed.Enabled() {
		if in.EncValid {
			st.Speed.Update(in.EncDeltaL, in.EncDeltaR)
		}
		f.PWML, f.PWMR = st.Speed.PWM()
		if st.Speed.Locked() {
			st.Armed = false
			st.Failsafe = true
			st.Reason = FAILSAFE_STALL
			AbortManeuver(st)
			st.Speed.Reset()
			f = ApplySafety(st, f)
		}
	} else if st.Speed.HasOpenLoopSlew() {
		if speedTick {
			st.Speed.Update(0, 0)
		}
		f.PWML, f.PWMR = st.Speed.PWM()
	} else {
		f.PWML, f.PWMR = f.Left, f.Right
	}

	// 二维云台 10ms 斜坡平滑（仅 CAP_GIMBAL 编译入固件）。
	f.GimbalPitchUs = 0
	f.GimbalYawUs = 0
	if caps&CAP_GIMBAL != 0 {
		if stopped || in.SuppressStart || st.Mode != prevMode ||
			(st.Failsafe && (!prevFailsafe || st.Reason != prevReason)) ||
			(st.Mode != MODE_RC && st.Mode != MODE_OFFBOARD) {
			st.Gimbal.Center(cfg.Gimbal)
			st.Gimbal.manualDiv = 0
		} else if st.Mode == MODE_RC && !st.Failsafe && in.PS2.Present {
			if centerPeriph {
				st.Gimbal.Center(cfg.Gimbal)
				st.Gimbal.manualDiv = 0
			} else {
				st.Gimbal.UpdateManual(in.PS2.Buttons, in.PS2.Pressed, cfg.Gimbal)
			}
		}
		f.GimbalPitchUs, f.GimbalYawUs = st.Gimbal.Step(cfg.Gimbal)
	}
	return f
}

func handleButtons(st *State, in *Inputs, cfg *Config, caps Caps, nowMs uint32) (stopped, centerPeriph bool) {
	if in.PS2.Buttons&BTN_SELECT != 0 {
		Stop(st, nowMs)
		if st.Mode == MODE_OFFBOARD {
			setModeCaps(st, caps, MODE_RC, nowMs)
		}
		return true, false
	}

	if st.Mode == MODE_OFFBOARD {
		if mode, ok := modeKeyTarget(in.PS2.Pressed, caps); ok {
			setModeCaps(st, caps, mode, nowMs)
		}
		return false, false
	}

	if in.PS2.Pressed&BTN_START != 0 && !in.SuppressStart {
		if st.Armed {
			Disarm(st)
		} else {
			Arm(st)
		}
	}

	if mode, ok := modeKeyTarget(in.PS2.Pressed, caps); ok {
		setModeCaps(st, caps, mode, nowMs)
	}

	if caps&CAP_STEER_SERVO != 0 && in.PS2.Pressed&BTN_R2 != 0 && st.Mode == MODE_RC {
		if !st.Armed || (in.PS2.LY > -5 && in.PS2.LY < 5 && in.PS2.LX > -5 && in.PS2.LX < 5) {
			if st.Steer == STEER_ACKERMANN {
				st.Steer = STEER_ARCADE
			} else {
				st.Steer = STEER_ACKERMANN
			}
		}
	}

	switch {
	case in.PS2.Pressed&BTN_TRIANGLE != 0:
		stepLevel(st, cfg, LEVEL_STEP)
	case in.PS2.Pressed&BTN_CROSS != 0:
		stepLevel(st, cfg, -LEVEL_STEP)
	case in.PS2.Pressed&BTN_SQUARE != 0:
		st.Level = 0
	}

	if st.Mode == MODE_RC && !st.Failsafe && in.PS2.Pressed&BTN_CIRCLE != 0 {
		centerPeriph = true
	}
	return false, centerPeriph
}

func modeKeyTarget(pressed uint16, caps Caps) (Mode, bool) {
	switch {
	case pressed&BTN_L1 != 0:
		return MODE_RC, true
	case pressed&BTN_L2 != 0 && caps&CAP_LINE != 0:
		return MODE_AUTO_LINE, true
	case pressed&BTN_R1 != 0 && caps&CAP_AUTO_AVOID != 0:
		return MODE_AUTO_AVOID, true
	}
	return 0, false
}

//go:noinline
func updateLine(st *State, in *Inputs, cfg *Config, caps Caps, nowMs uint32) DriveFrame {
	f := DriveFrame{SonarAngle: SONAR_CENTER_DEG}
	if !st.Armed || st.Failsafe {
		if st.Line.Active {
			f.Flags |= FLAG_LINE_ACTIVE
		}
		st.PID.Reset()
		st.Line.LastError = 0
		st.Line.Lost = false
		st.Line.LostSinceMs = 0
		st.Line.HasLastMs = false
		return f
	}

	wasLost := st.Line.Lost
	err, active, lostMs := UpdateLine(&st.Line, in.Line, cfg.Line.Order, nowMs)
	if active {
		f.Flags |= FLAG_LINE_ACTIVE
	}
	if active == wasLost {
		st.PID.ClearDerivative()
	}

	if !active {
		stop := cfg.Line.LostPolicy == LOST_LINE_STOP
		if !stop && lostMs > cfg.Line.LostMs {
			stop = cfg.Line.LostPolicy != LOST_LINE_CONTINUE
		}
		if stop {
			st.PID.Reset()
			st.Line.HasLastMs = false
			return f
		}
	}

	throttle := st.Level
	if !active {
		throttle = st.Level / 2
	}

	dtMs := clampDtMs(nowMs, st.Line.LastMs, st.Line.HasLastMs)
	st.Line.LastMs = nowMs
	st.Line.HasLastMs = true

	turn := LineTurnDt(err, st.Level, dtMs, &st.PID)
	f.Throttle = Clamp100(int32(throttle))
	f.Turn = turn
	f.Left, f.Right, f.Steering = mixSteer(st.Steer, caps, f.Throttle, f.Turn)
	return f
}

//go:noinline
func updateAuto(st *State, in *Inputs, cfg *Config, caps Caps, nowMs uint32) DriveFrame {
	out := UpdateAvoid(&st.Avoid, AvoidInput{
		NowMs:          nowMs,
		DistMM:         in.SonarMM,
		DistValid:      in.SonarValid,
		IRLeft:         in.IRLeft,
		IRRight:        in.IRRight,
		YawCentiDeg:    in.YawCentiDeg,
		IMUOK:          in.IMUOK,
		Armed:          st.Armed && !st.Failsafe,
		CruiseThrottle: st.Level,
		Steer:          st.Steer,
		Caps:           caps,
		Config:         &cfg.Avoid,
		Heading:        &st.Heading,
	})

	f := DriveFrame{
		Throttle:   out.Throttle,
		Turn:       out.Turn,
		Left:       out.Left,
		Right:      out.Right,
		Steering:   out.Steering,
		SonarAngle: out.SonarAngle,
	}
	if out.Avoiding {
		f.Flags |= FLAG_AVOIDING
	}
	if out.Brake {
		f.Flags |= FLAG_BRAKE
	}
	if obstacleDetected(in.IRLeft, in.IRRight, in.SonarValid, in.SonarMM, cfg.Avoid.ObstacleDistThresholdMM) {
		f.Flags |= FLAG_OBSTACLE
	}
	return f
}

func stepLevel(st *State, cfg *Config, delta int16) {
	level := st.Level + delta
	if level > cfg.MaxLevel {
		level = cfg.MaxLevel
	}
	if level < 0 {
		level = 0
	}
	st.Level = level
}

func obstacleDetected(irLeft, irRight, distValid bool, distMM, thresholdMM int32) bool {
	return irLeft || irRight || (distValid && distMM >= 0 && distMM < thresholdMM)
}

func clampDtMs(nowMs, lastMs uint32, hasLast bool) int32 {
	if hasLast {
		if d := nowMs - lastMs; d > 0 {
			if d > 100 {
				return 100
			}
			return int32(d)
		}
	}
	return 10
}
