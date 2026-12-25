// Offboard 上位机模式（MODE_OFFBOARD）输出：支持 Drive / Wheel 与本地 100Hz 闭环机动原语（TurnAngle / DriveDistance）。
package control

const offboardObstacleHysteresisMM int32 = 30

//go:noinline
func updateLink(st *State, in *Inputs, cfg *Config, caps Caps, nowMs uint32) DriveFrame {
	h := &in.Host

	// 1. 新机动请求启动（仅武装且无故障时启动）；新 Drive/Wheel 命令则抢占并取消在途机动。
	if h.Maneuver.Kind != MANEUVER_KIND_NONE && st.Armed && !st.Failsafe {
		startManeuver(st, in, cfg, caps, h.Maneuver, nowMs)
	} else if (h.DriveSet || h.WheelSet) && st.Maneuver.IsRunning() {
		CancelManeuver(st)
	}

	// 2. 若闭环机动原语正在运行，由 100Hz 本地机动闭环接管本拍输出。
	if st.Maneuver.IsRunning() {
		if !st.Armed || st.Failsafe {
			AbortManeuver(st)
			return DriveFrame{SonarAngle: -1}
		}
		return stepManeuver(st, in, cfg, caps, nowMs)
	}

	// 3. 普通 Offboard 驾驶：直接轮速优先，否则按底盘转向策略混控。
	f := DriveFrame{SonarAngle: -1}
	switch {
	case h.WheelSet:
		f.Left = Clamp100(int32(h.Left))
		f.Right = Clamp100(int32(h.Right))
	case h.DriveSet:
		f.Throttle = Clamp100(int32(h.Throttle))
		f.Turn = Clamp100(int32(h.Turn))
		steer := st.Steer
		if steer == STEER_ACKERMANN && f.Throttle == 0 && f.Turn != 0 {
			steer = STEER_ARCADE
		}
		f.Left, f.Right, f.Steering = mixSteer(steer, caps, f.Throttle, f.Turn)
	}

	if !cfg.OffboardObstacleGate {
		return f
	}

	// 4. 统一前向防撞门控（30mm 迟滞 + 前向 IR 限速；倒车与原地转放行脱困）。
	sonarBlocked := false
	if cfg.Avoid.ObstacleDistThresholdMM > 0 && in.SonarValid && in.SonarMM >= 0 {
		if in.SonarMM < cfg.Avoid.ObstacleDistThresholdMM {
			st.OffboardObstacleLatched = true
		} else if st.OffboardObstacleLatched && in.SonarMM >= cfg.Avoid.ObstacleDistThresholdMM+offboardObstacleHysteresisMM {
			st.OffboardObstacleLatched = false
		}
		sonarBlocked = st.OffboardObstacleLatched
	} else {
		st.OffboardObstacleLatched = false
	}
	irBlocked := in.IRLeft || in.IRRight
	if irBlocked || sonarBlocked {
		f.Flags |= FLAG_OBSTACLE
	}

	if int32(f.Left)+int32(f.Right) <= 0 {
		return f
	}
	if irBlocked {
		if cfg.IRThrottleLimit <= 0 {
			f.Throttle, f.Turn, f.Left, f.Right = 0, 0, 0, 0
			f.Flags |= FLAG_BRAKE
			return f
		}
		maxPos := f.Left
		if f.Right > maxPos {
			maxPos = f.Right
		}
		if maxPos > cfg.IRThrottleLimit {
			limit := int32(cfg.IRThrottleLimit)
			denom := int32(maxPos)
			f.Left = int16(int32(f.Left) * limit / denom)
			f.Right = int16(int32(f.Right) * limit / denom)
		}
		if f.Throttle > cfg.IRThrottleLimit {
			f.Throttle = cfg.IRThrottleLimit
		}
	}
	if sonarBlocked {
		f.Throttle, f.Turn, f.Left, f.Right = 0, 0, 0, 0
		f.Flags |= FLAG_BRAKE
	}
	return f
}
