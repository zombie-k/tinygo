package mpudmp

// YawCentiDegFromQuat：yaw = atan2(2(qx*qy - qw*qz), 2(qw²+qx²)-1)，单位 0.01°。
func YawCentiDegFromQuat(w, x, y, z int16) int32 {
	qw, qx, qy, qz := int32(w), int32(x), int32(y), int32(z)
	num := 2 * (qx*qy - qw*qz)
	den := 2*(qw*qw+qx*qx) - int32(quatScale)*int32(quatScale)
	if den == 0 {
		if num >= 0 {
			return 9000
		}
		return -9000
	}
	return atan2CentiDeg(num, den)
}

// PitchRollCentiDegFromQuat
//
//	pitch ≈ atan2(2(qw*qy - qz*qx), …) 简化为对重力投影的 atan2
//	roll  ≈ atan2(2(qw*qx + qy*qz), …)
//
// 单位 0.01°。无磁力计时俯仰/横滚由加速度在融合里稳住，偏航仍会慢漂。
func PitchRollCentiDegFromQuat(w, x, y, z int16) (pitch, roll int32) {
	qw, qx, qy, qz := int32(w), int32(x), int32(y), int32(z)
	// roll: atan2(2(qw*qx + qy*qz), qw² - qx² - qy² + qz²)
	rollNum := 2 * (qw*qx + qy*qz)
	rollDen := qw*qw - qx*qx - qy*qy + qz*qz
	roll = atan2CentiDeg(rollNum, rollDen)

	// pitch: atan2(2(qw*qy - qz*qx), qw² + qx² - qy² - qz²) 的常用形式；
	// 也可用 asin(2(qw*qy - qz*qx))；此处用 atan2 保持同一套近似。
	pitchNum := 2 * (qw*qy - qz*qx)
	pitchDen := qw*qw + qx*qx - qy*qy - qz*qz
	pitch = atan2CentiDeg(pitchNum, pitchDen)
	return
}

func atan2CentiDeg(y, x int32) int32 {
	negY := y < 0
	negX := x < 0
	if y < 0 {
		y = -y
	}
	if x < 0 {
		x = -x
	}
	u, v := y, x
	q45 := false
	if u > v {
		u, v = v, u
		q45 = true
	}
	if v == 0 {
		v = 1
	}
	base := int32((4500 * uint32(u)) / uint32(v))
	if base > 4500 {
		base = 4500
	}
	if q45 {
		base = 9000 - base
	}
	if negX && !negY {
		base = 18000 - base
	} else if negX && negY {
		base = 18000 + base
	} else if !negX && negY {
		base = 36000 - base
	}
	if base > 18000 {
		base -= 36000
	}
	return base
}
