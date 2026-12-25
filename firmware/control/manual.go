// 手动模式（MODE_RC）摇杆映射与前向红外限速。
package control

func updateManual(st *State, in *Inputs, cfg *Config, caps Caps) DriveFrame {
	throttle := int32(in.PS2.LY) * int32(st.Level) / 100
	turn := int32(in.PS2.LX) * int32(cfg.SteeringGainPct) / 100

	sonarAngle := SONAR_CENTER_DEG
	if caps&CAP_SONAR_SERVO != 0 {
		sonarAngle = sonarAngleFromStick(in.PS2.RX)
	}
	f := DriveFrame{SonarAngle: sonarAngle}
	if in.IRLeft || in.IRRight {
		f.Flags |= FLAG_OBSTACLE
		if throttle > int32(cfg.IRThrottleLimit) {
			throttle = int32(cfg.IRThrottleLimit)
		}
	}

	f.Throttle = Clamp100(throttle)
	f.Turn = Clamp100(turn)
	f.Left, f.Right, f.Steering = mixSteer(st.Steer, caps, f.Throttle, f.Turn)
	return f
}

func sonarAngleFromStick(rx int16) int16 {
	angle := (100 - int32(rx)) * 180 / 200
	if angle < 0 {
		return 0
	}
	if angle > 180 {
		return 180
	}
	return int16(angle)
}
