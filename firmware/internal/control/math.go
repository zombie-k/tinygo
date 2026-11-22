package control

// Clamp100 limits v to the [-100, 100] actuator range.
func Clamp100(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}

// ArcadeMix blends throttle and turn for a differential (skid-steer) chassis.
// The left/right sum may exceed 100; when it does both sides are scaled by the
// same factor so the turn ratio is preserved instead of clipping one side.
func ArcadeMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	l := t + u
	r := t - u

	max := l
	if max < 0 {
		max = -max
	}
	if r > max {
		max = r
	} else if -r > max {
		max = -r
	}
	if max > 100 {
		l = l * 100 / max
		r = r * 100 / max
	}
	return Clamp100(l), Clamp100(r)
}

// AckermannMix keeps the outer wheel at throttle and slows the inner wheel in
// proportion to turn. turn > 0 is a right turn (right wheel inner), turn < 0
// is a left turn. Reverse behaves the same by magnitude.
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	var l, r int32
	switch {
	case u > 0:
		l = t
		r = t * (100 - u) / 100
	case u < 0:
		l = t * (100 + u) / 100
		r = t
	default:
		l = t
		r = t
	}
	return Clamp100(l), Clamp100(r)
}

// TankMix returns counter-rotating wheel speeds for a spin turn. The steering
// servo should stay centered while this is used.
func TankMix(speed int16, turnLeft bool) (left, right int16) {
	s := int32(Clamp100(int32(speed)))
	if turnLeft {
		return Clamp100(-s), Clamp100(s)
	}
	return Clamp100(s), Clamp100(-s)
}

// TurnPulseNs maps turn [-100, 100] to a steering-servo pulse in nanoseconds.
// The trim offsets the center; the extremes stay pinned to the calibrated
// MinPulseNs/MaxPulseNs so a trim cannot drive the servo past its limits.
func TurnPulseNs(turn int16, cfg ServoConfig) int32 {
	t := int64(Clamp100(int32(turn)))
	center := int64(cfg.MidPulseNs) + int64(cfg.TrimNs)

	var pulse int64
	switch {
	case t < 0:
		pulse = center + t*(center-int64(cfg.MinPulseNs))/100
	case t > 0:
		pulse = center + t*(int64(cfg.MaxPulseNs)-center)/100
	default:
		pulse = center
	}

	if pulse < int64(cfg.MinPulseNs) {
		pulse = int64(cfg.MinPulseNs)
	}
	if pulse > int64(cfg.MaxPulseNs) {
		pulse = int64(cfg.MaxPulseNs)
	}
	return int32(pulse)
}
