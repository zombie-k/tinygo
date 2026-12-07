// Link 上位机驾驶输出。
package control

// 本文件实现 Offboard 模式的输出：只读取 Host 的 DriveSet/WheelSet，
// 命令锁存与超时判定由 comm 层负责；没有驾驶命令时运动输出全零。
// SonarAngle=-1 表示“舵机保持不动”，上位机用显式舵机命令控制它。

// updateLink 执行一个 Link tick。上位机拥有车辆，命令要么是直接轮速对，
// 要么是油门/转向对（按底盘混控）。没有驾驶命令时运动输出为零（链路存活
// 由 Host.LastDriveMs 表示，UpdateSafety 已提前检查）。SonarAngle -1 表示
// 保持舵机不动：上位机通过显式舵机命令移动它，驾驶命令从不带舵机角。
func updateLink(in Inputs, cfg Config) DriveFrame {
	f := DriveFrame{SonarAngle: -1}
	h := in.Host
	switch {
	case h.WheelSet:
		// 直接轮速优先：WheelSet 与 DriveSet 同时置位时不再混控。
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
