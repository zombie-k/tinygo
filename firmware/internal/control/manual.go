package control

// updateManual runs one Manual tick. Throttle is scaled by the operator level
// while turn is not: SteeringGainPct alone sets the steering authority, so a
// slow car can still steer full lock. PS2Input.RY must already be
// forward-positive (the hardware applies the legacy GetStick inversion); LX is
// right-positive. The left stick's Y axis drives the sonar servo.
func updateManual(st *State, in Inputs, cfg Config) DriveFrame {
	throttle := int32(in.PS2.RY) * int32(st.Level) / 100
	turn := int32(in.PS2.LX) * int32(cfg.SteeringGainPct) / 100

	f := DriveFrame{SonarAngle: sonarAngleFromStick(in.PS2.LY)}
	if in.IRLeft || in.IRRight {
		f.Flags |= FlagObstacle
		// Front IR limits forward speed only; reversing away is allowed.
		if throttle > int32(cfg.IRThrottleLimit) {
			throttle = int32(cfg.IRThrottleLimit)
		}
	}

	f.Throttle = Clamp100(throttle)
	f.Turn = Clamp100(turn)
	f.Steering = f.Turn
	f.Left, f.Right = mixWheels(cfg.Chassis, f.Throttle, f.Turn)
	return f
}

// sonarAngleFromStick maps the LY stick [-100, 100] to the sonar servo angle
// [0, 180]. A zero stick is straight ahead (90). The ±90 range the PS2 driver
// reports reaches 9..171, matching the legacy SetFromStick pulse span.
func sonarAngleFromStick(ly int16) int16 {
	angle := (int32(ly) + 100) * 180 / 200
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return int16(angle)
}
