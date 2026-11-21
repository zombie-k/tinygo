package mpu6050

// applyDeadzone：|ω| < thr 则视为 0（µ°/s）。
func applyDeadzone(omega, thr int32) int32 {
	if thr <= 0 {
		return omega
	}
	if omega > -thr && omega < thr {
		return 0
	}
	return omega
}

// selectAxis 按 yawAxis 取 X / Y / Z 角速度（已减零偏）。
func selectAxis(yawAxis uint8, gx, gy, gz int32) int32 {
	switch yawAxis {
	case YawAxisX:
		return gx
	case YawAxisY:
		return gy
	default:
		return gz
	}
}

// integrateYawµdeg 将角速度积分一步。
//
//	omegaµdps：µ°/s（已减零偏、已死区）
//	sign：+1 / -1
//	dtMs：毫秒，须 > 0
//
// 返回应加到累加器上的增量，单位 µ°：
//
//	Δψ_µ° = omega_µ°/s * dt_s = omega * dtMs / 1000
func integrateYawµdeg(omegaµdps, sign int32, dtMs int64) int32 {
	if dtMs <= 0 || omegaµdps == 0 {
		return 0
	}
	if sign == 0 {
		sign = 1
	}
	return int32((int64(omegaµdps) * int64(sign) * dtMs) / 1000)
}

// µdegToDegrees / µdegToCentiDeg 累加器换算。
func µdegToDegrees(accµdeg int32) int32  { return accµdeg / 1_000_000 }
func µdegToCentiDeg(accµdeg int32) int32 { return accµdeg / 10_000 }
