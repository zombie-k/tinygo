package control

// 模式编号（与 protocol 遥测 Mode 字段一致）
const (
	ModeManual  uint8 = 0
	ModeTracker uint8 = 1
	ModeAuto    uint8 = 2
	ModeLink    uint8 = 3
)

// Drive 底盘期望：油门/转向均为 -100..100
type Drive struct {
	Throttle int16
	Turn     int16
}

// ArcadeMix 差速混控 → 左右轮速 -100..100
func ArcadeMix(throttle, turn int16) (left, right int16) {
	left = clamp(throttle + turn)
	right = clamp(throttle - turn)
	return
}

// AckermannMix 简易阿克曼：内侧减速
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := clamp(throttle)
	u := turn
	if u < 0 {
		u = -u
	}
	if u > 100 {
		u = 100
	}
	inner := t * (100 - u) / 100
	if turn >= 0 {
		return t, inner
	}
	return inner, t
}

func clamp(v int16) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return v
}

// StickFromAxis PS2 0..255 摇杆 → -100..100（中位约 128）
func StickFromAxis(v byte) int16 {
	n := int16(v) - 128
	if n > -8 && n < 8 {
		return 0
	}
	return n * 100 / 128
}
