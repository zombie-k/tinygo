package car

// ServoConfig 描述一路舵机的脉宽范围与 PCA9685 周期。
type ServoConfig struct {
	MinPulseNs     int
	MaxPulseNs     int
	PeriodUs       int
	TickResolution uint32
}

// Clamp100 将任意整数限制在 -100..100。
func Clamp100(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}

// NormalizeMotorSpeed 把 -100..100 的速度拆成方向与绝对值。
// 方向：1 前进，-1 后退，0 停止。超出范围先夹紧。
func NormalizeMotorSpeed(speed int16) (dir int8, magnitude int16) {
	if speed > 100 {
		speed = 100
	}
	if speed < -100 {
		speed = -100
	}
	switch {
	case speed > 0:
		return 1, speed
	case speed < 0:
		return -1, -speed
	default:
		return 0, 0
	}
}

// ArcadeMix 差速混控：左 = 油门 + 转向，右 = 油门 - 转向。
func ArcadeMix(throttle, turn int16) (left, right int16) {
	return Clamp100(int32(throttle) + int32(turn)),
		Clamp100(int32(throttle) - int32(turn))
}

// AckermannMix 阿克曼混控：转向内侧轮降速，外侧轮保持。
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := Clamp100(int32(throttle))
	s := Clamp100(int32(turn))
	switch {
	case s > 0:
		return t, int16(int32(t) * int32(100-s) / 100)
	case s < 0:
		return int16(int32(t) * int32(100+s) / 100), t
	default:
		return t, t
	}
}

// WheelToArcade 把左右轮速度反解为油门/转向，便于 Link 模式使用。
func WheelToArcade(left, right int16) (throttle, turn int16) {
	l := int32(Clamp100(int32(left)))
	r := int32(Clamp100(int32(right)))
	return Clamp100((l + r) / 2), Clamp100((l - r) / 2)
}

// ServoTurnPulse 把 -100..100 的转向量映射到前轮舵机脉宽。
func ServoTurnPulse(turn int16, cfg ServoConfig) int {
	t := int64(Clamp100(int32(turn)))
	return int(int64(cfg.MinPulseNs) +
		int64(cfg.MaxPulseNs-cfg.MinPulseNs)*(t+100)/200)
}

// ServoAnglePulse 把 0..180 的角度映射到舵机脉宽。
func ServoAnglePulse(angle int, cfg ServoConfig) int {
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	return int(int64(cfg.MinPulseNs) +
		int64(cfg.MaxPulseNs-cfg.MinPulseNs)*int64(angle)/180)
}

// PulseToTick 把纳秒脉宽换算为 PCA9685 的比较值。
// 反向安装时 ServoConfig 的 Min/Max 会对调（Min > Max），这里先归一化
// 再夹紧，保证两个端点都能映射到各自的 tick，而不是被夹到同一端。
func PulseToTick(pulseNs int, cfg ServoConfig) uint32 {
	if cfg.TickResolution == 0 || cfg.PeriodUs <= 0 {
		return 0
	}
	lo, hi := cfg.MinPulseNs, cfg.MaxPulseNs
	if lo > hi {
		lo, hi = hi, lo
	}
	if pulseNs < lo {
		pulseNs = lo
	}
	if pulseNs > hi {
		pulseNs = hi
	}
	tick := uint32(pulseNs/1000) * cfg.TickResolution / uint32(cfg.PeriodUs)
	if tick >= cfg.TickResolution {
		tick = cfg.TickResolution - 1
	}
	return tick
}
