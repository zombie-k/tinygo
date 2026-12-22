// Link 上位机驾驶输出。
package control

// 本文件实现 Offboard 模式的输出：只读取 Host 的 DriveSet/WheelSet，
// 命令锁存与超时判定由 comm 层负责；没有驾驶命令时运动输出全零。
// SonarAngle=-1 表示“舵机保持不动”，上位机用显式舵机命令控制它。

// offboardObstacleHysteresisMM 是 Offboard 超声急停释放滞回（mm），避免在阈值附近抖动蹿车。
const offboardObstacleHysteresisMM int32 = 30

// updateLink 执行一个 Link tick。上位机拥有车辆，命令要么是直接轮速对，
// 要么是油门/转向对（按底盘混控）。没有驾驶命令时运动输出为零（链路存活
// 由 Host.LastDriveMs 表示，UpdateSafety 已提前检查）。SonarAngle -1 表示
// 保持舵机不动：上位机通过显式舵机命令移动它，驾驶命令从不带舵机角。
//
// 当 cfg.OffboardObstacleGate 启用时，在统一轮速域对净前进（Left+Right > 0）施加
// 前向 IR 限速与带 30mm 滞回的超声急停（并置 FLAG_OBSTACLE + FLAG_BRAKE），
// 消除 DriveSet 与 WheelSet 门控语义分裂；纯原地旋转（Left+Right == 0）与倒车放行以便脱困。
func updateLink(st *State, in Inputs, cfg Config, caps Caps) DriveFrame {
	f := DriveFrame{SonarAngle: -1}
	h := in.Host
	switch {
	case h.WheelSet:
		// 直接轮速优先：WheelSet 与 DriveSet 同时置位时不再混控。
		f.Left = Clamp100(int32(h.Left))
		f.Right = Clamp100(int32(h.Right))
	case h.DriveSet:
		f.Throttle = Clamp100(int32(h.Throttle))
		f.Turn = Clamp100(int32(h.Turn))
		steer := st.Steer
		// Offboard 阿克曼零油门纯转向时 AckermannMix 轮速恒为 0；本拍自动切差速原地转并前轮回中。
		if steer == STEER_ACKERMANN && f.Throttle == 0 && f.Turn != 0 {
			steer = STEER_ARCADE
		}
		f.Left, f.Right, f.Steering = mixSteer(steer, caps, f.Throttle, f.Turn)
	}

	if !cfg.OffboardObstacleGate {
		return f
	}

	// 实时更新超声滞回锁存状态与障碍标志，保证即使静止时 FLAG_OBSTACLE 也与传感器真实一致。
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

	// 仅门控净前进（Left+Right > 0）；倒车（<0）与原地旋转（==0）保持一致行为放行脱困。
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
