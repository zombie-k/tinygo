// 手动模式输出。
package control

// 本文件实现手动模式映射：
// 油门 = LY * level / 100，转向 = LX * SteeringGainPct / 100，
// 前向 IR 触发时只把油门限制到 IRThrottleLimit（默认 30），倒车不受限；
// RX 映射声呐舵机水平扫角 180°(左)..90°(中)..0°(右)（无扫描舵机时固定 90°）。

// updateManual 执行一个手动 tick。油门按操作员速度档缩放，转向不缩放：
// 转向权限只由 SteeringGainPct 决定，因此慢速也能打满舵。PS2Input.LY 必须
// 已经前向为正（硬件层完成旧 GetStick 的反转），LX/RX 右向为正。右摇杆 X 轴
// 驱动声呐水平扫角（左推看左 180°，右推看右 0°，与 avoidScanAngles 坐标系一致）。
func updateManual(st *State, in Inputs, cfg Config, caps Caps) DriveFrame {
	throttle := int32(in.PS2.LY) * int32(st.Level) / 100
	turn := int32(in.PS2.LX) * int32(cfg.SteeringGainPct) / 100

	sonarAngle := SONAR_CENTER_DEG
	if caps&CAP_SONAR_SERVO != 0 {
		sonarAngle = sonarAngleFromStick(in.PS2.RX)
	}
	f := DriveFrame{SonarAngle: sonarAngle}
	if in.IRLeft || in.IRRight {
		f.Flags |= FLAG_OBSTACLE
		// 前向 IR 只限制前进速度，允许倒车驶离。
		if throttle > int32(cfg.IRThrottleLimit) {
			throttle = int32(cfg.IRThrottleLimit)
		}
	}

	f.Throttle = Clamp100(throttle)
	f.Turn = Clamp100(turn)
	f.Left, f.Right, f.Steering = mixSteer(st.Steer, caps, f.Throttle, f.Turn)
	return f
}

// sonarAngleFromStick 把 RX 摇杆 [-100,100]（右推为正）映射为声呐水平扫角 [0,180]，
// 公式 angle=(100-rx)*180/200：左推(-100)→180°(左)、居中(0)→90°(正前)、右推(+100)→0°(右)。
func sonarAngleFromStick(rx int16) int16 {
	angle := (100 - int32(rx)) * 180 / 200
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return int16(angle)
}
