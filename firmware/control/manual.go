// 手动模式输出。
package control

// 本文件实现手动模式映射：
// 油门 = LY * level / 100，转向 = LX * SteeringGainPct / 100，
// 前向 IR 触发时只把油门限制到 IRThrottleLimit（默认 30），倒车不受限；
// RY 映射声呐舵机 0..180°（LY=0 时正前方 90°）。

// updateManual 执行一个手动 tick。油门按操作员速度档缩放，转向不缩放：
// 转向权限只由 SteeringGainPct 决定，因此慢速也能打满舵。PS2Input.LY 必须
// 已经前向为正（硬件层完成旧 GetStick 的反转），LX 右向为正。右摇杆 Y 轴
// 驱动声呐舵机。
func updateManual(st *State, in Inputs, cfg Config) DriveFrame {
	throttle := int32(in.PS2.LY) * int32(st.Level) / 100
	turn := int32(in.PS2.LX) * int32(cfg.SteeringGainPct) / 100

	f := DriveFrame{SonarAngle: sonarAngleFromStick(in.PS2.RY)}
	if in.IRLeft || in.IRRight {
		f.Flags |= FLAG_OBSTACLE
		// 前向 IR 只限制前进速度，允许倒车驶离。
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

// sonarAngleFromStick 把 LY 摇杆 [-100,100] 映射为声呐舵机角 [0,180]，
// 公式 angle=(ly+100)*180/200：0 摇杆对应正前方 90°。
// PS2 驱动报出的 ±90 范围对应 9..171，与旧 SetFromStick 的脉宽跨度一致。
func sonarAngleFromStick(ly int16) int16 {
	angle := (int32(ly) + 100) * 180 / 200
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return int16(angle)
}
