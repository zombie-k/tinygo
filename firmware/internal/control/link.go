package control

// updateLink runs one Link tick. The host owns the car, so the only commands
// are a wheel pair or a throttle/turn pair, mixed per chassis. With no drive
// command the frame is zeroed (the link stays alive through Host.LastDriveMs,
// which UpdateSafety checked earlier). SonarAngle -1 means "leave the servo
// alone": the host moves it with explicit servo commands, never with driving.
func updateLink(in Inputs, cfg Config) DriveFrame {
	f := DriveFrame{SonarAngle: -1}
	h := in.Host
	switch {
	case h.WheelSet:
		f.Left = Clamp100(int32(h.Left))
		f.Right = Clamp100(int32(h.Right))
	case h.DriveSet:
		f.Throttle = Clamp100(int32(h.Throttle))
		f.Turn = Clamp100(int32(h.Turn))
		f.Steering = f.Turn
		f.Left, f.Right = mixWheels(cfg.Chassis, f.Throttle, f.Turn)
	}
	return f
}
