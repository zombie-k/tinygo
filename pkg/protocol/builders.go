package protocol

import "errors"

var (
	// ErrAngleOutOfRange 表示舵机或云台角度超出 0..180°。
	ErrAngleOutOfRange = errors.New("protocol: angle out of range 0..180")
	// ErrUnsupportedChannel 表示不支持的舵机通道号。
	ErrUnsupportedChannel = errors.New("protocol: unsupported servo channel")
)

func putBE16(dst []byte, v int16) {
	putBEU16(dst, uint16(v))
}

func putBEU16(dst []byte, u uint16) {
	dst[0] = byte(u >> 8)
	dst[1] = byte(u)
}

func clampAngleDeg(angle int) uint8 {
	if angle < 0 {
		return 0
	}
	if angle > 180 {
		return 180
	}
	return uint8(angle)
}

// StopFrame 构造 System.Stop：永远受理的急停，固件停车并 disarm。
func StopFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_STOP, seq, nil)
}

// PingFrame 构造 System.Ping（只读探活）。
func PingFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, seq, nil)
}

// StatusFrame 构造 System.Status（只读查询）；成功响应载荷为
// [result,mode,armed,level,flags]（新固件附带大端 u16 [caps_hi,caps_lo]）。
func StatusFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_STATUS, seq, nil)
}

// ModeFrame 构造 System.SetMode，mode 取 MODE_RC..MODE_OFFBOARD。
func ModeFrame(seq uint8, mode Mode) Frame {
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_SET_MODE, seq, []byte{byte(mode)})
}

func boolFrame(dev, cmd, seq uint8, v bool) Frame {
	var p [1]byte
	if v {
		p[0] = 1
	}
	return NewFrame(TYPE_REQ, dev, cmd, seq, p[:])
}

func be16x3Frame(dev, cmd, seq uint8, a, b, c int16) Frame {
	var p [6]byte
	putBE16(p[0:], a)
	putBE16(p[2:], b)
	putBE16(p[4:], c)
	return NewFrame(TYPE_REQ, dev, cmd, seq, p[:])
}

// ArmFrame 构造 System.SetReady：armed=true 仅在 Offboard 模式内受理（武装并
// 清除故障锁存）；armed=false 在任何状态都受理（有序解除武装）。
func ArmFrame(seq uint8, armed bool) Frame {
	return boolFrame(DEV_SYSTEM, CMD_SYSTEM_SET_READY, seq, armed)
}

// TelemetryEnableFrame 构造 System.SetTelemetry（开启或关闭 10Hz 遥测推送）。
func TelemetryEnableFrame(seq uint8, enabled bool) Frame {
	return boolFrame(DEV_SYSTEM, CMD_SYSTEM_SET_TELEMETRY, seq, enabled)
}

// DriveFrame 构造 Chassis.SetDrive：throttle/turn 为 int8 百分比（-100..100）。
// 仅 Offboard 且已武装时受理；固件会锁存最后一条驱动并以 500ms 超时兜底。
func DriveFrame(seq uint8, throttle, turn int8) Frame {
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, seq, []byte{byte(throttle), byte(turn)})
}

// WheelFrame 构造 Chassis.SetWheel：left/right 为 int8 百分比（-100..100）。
// 与 SetDrive 一样仅 Offboard+armed 受理。
func WheelFrame(seq uint8, left, right int8) Frame {
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_WHEEL, seq, []byte{byte(left), byte(right)})
}

// PIDFrame 构造 Chassis.SetPID：Kp/Ki/Kd 为三个大端 int16，调用方须先把
// 浮点增益 ×1000（例如 Kp=1.5 → 1500）。仅未武装或 Offboard 时允许调参。
func PIDFrame(seq uint8, kp, ki, kd int16) Frame {
	return be16x3Frame(DEV_CHASSIS, CMD_CHASSIS_SET_PID, seq, kp, ki, kd)
}

// LevelFrame 构造 Chassis.SetLevel（速度档 0..255，固件再按 MaxLevel 夹紧）。
func LevelFrame(seq, level uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_SET_LEVEL, seq, []byte{level})
}

// SpeedPIDFrame 构造 Chassis.SetSpeedPID：编码器闭环速度环的 Kp/Ki/Kd，
// 三个大端 int16，调用方须先把浮点增益 ×1000。仅未武装或 Offboard 时允许调参。
func SpeedPIDFrame(seq uint8, kp, ki, kd int16) Frame {
	return be16x3Frame(DEV_CHASSIS, CMD_CHASSIS_SET_SPEED_PID, seq, kp, ki, kd)
}

// ClosedLoopFrame 构造 Chassis.SetClosedLoop：1=启用编码器速度环，
// 0=关闭并退回目标直通 PWM。仅 PERM_TUNE（未武装或 Offboard）受理。
func ClosedLoopFrame(seq uint8, enabled bool) Frame {
	return boolFrame(DEV_CHASSIS, CMD_CHASSIS_SET_CLOSED_LOOP, seq, enabled)
}

// MaxPulsesFrame 构造 Chassis.SetMaxPulses：左右轮满速 50ms 编码器脉冲数，
// 各为大端 u16，必须 >0。仅 PERM_TUNE 受理。
func MaxPulsesFrame(seq uint8, left, right uint16) Frame {
	var p [4]byte
	putBEU16(p[0:], left)
	putBEU16(p[2:], right)
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_SET_MAX_PULSES, seq, p[:])
}

// HeadingPIFrame 构造 Chassis.SetHeadingPI：Auto 巡航 IMU 航向保持 Kp/Ki/死区(0.01°)。
func HeadingPIFrame(seq uint8, kp, ki, deadbandCentiDeg int16) Frame {
	var p [6]byte
	putBE16(p[0:], kp)
	putBE16(p[2:], ki)
	putBE16(p[4:], deadbandCentiDeg)
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_SET_HEADING_PI, seq, p[:])
}

// SteerStrategyFrame 构造 Chassis.SetSteer：false=差速(AR)，true=阿克曼(AK)。
// 仅 CAP_STEER_SERVO 车型且 PERM_TUNE 静止态受理。
func SteerStrategyFrame(seq uint8, ackermann bool) Frame {
	return boolFrame(DEV_CHASSIS, CMD_CHASSIS_SET_STEER, seq, ackermann)
}

// SteeringCenterFrame 构造 Steering.Center（转向/云台回中）。
func SteeringCenterFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_CENTER, seq, nil)
}

// ResetYawFrame 构造 IMU.ResetYaw（清零 IMU 偏航积分）。
func ResetYawFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_IMU, CMD_IMU_RESET_YAW, seq, nil)
}

// ServoAngleFrame 构造舵机角度请求：ch0 = Steering.SetAngle（转向/云台俯仰），
// ch1 = Sonar.SetServoAngle（声呐扫描舵机）；角度 0..180。
func ServoAngleFrame(seq, ch, angle uint8) (Frame, error) {
	if angle > 180 {
		return Frame{}, ErrAngleOutOfRange
	}
	switch ch {
	case 0:
		return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_ANGLE, seq, []byte{angle}), nil
	case 1:
		return NewFrame(TYPE_REQ, DEV_SONAR, CMD_SONAR_SET_SERVO, seq, []byte{angle}), nil
	default:
		return Frame{}, ErrUnsupportedChannel
	}
}

// PitchFrame 将俯仰角饱和夹紧到 0..180° 后构造单轴俯仰帧（DEV_STEERING / CMD_STEERING_ANGLE）。
func PitchFrame(seq uint8, pitch int) Frame {
	return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_ANGLE, seq, []byte{clampAngleDeg(pitch)})
}

// GimbalFrame 将俯仰与水平角饱和夹紧到 0..180° 后构造双轴云台原子帧（CMD_STEERING_GIMBAL）。
func GimbalFrame(seq uint8, pitch, yaw int) Frame {
	return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_GIMBAL, seq, []byte{clampAngleDeg(pitch), clampAngleDeg(yaw)})
}

// ServoPulseFrame 构造舵机脉宽请求：ch0 = Steering.SetPulse，ch1 = Sonar.SetPulse。
// 载荷为 u16 大端，线上单位是微秒（µs），固件内部再 ×1000 换算成 ns。
func ServoPulseFrame(seq, ch uint8, us uint16) (Frame, error) {
	var p [2]byte
	putBEU16(p[:], us)
	switch ch {
	case 0:
		return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_PULSE, seq, p[:]), nil
	case 1:
		return NewFrame(TYPE_REQ, DEV_SONAR, CMD_SONAR_SET_PULSE, seq, p[:]), nil
	default:
		return Frame{}, ErrUnsupportedChannel
	}
}

// SonarFrame 构造 Sonar.Read（只读测距）。
func SonarFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_SONAR, CMD_SONAR_READ, seq, nil)
}

// OffboardStartupFrames 返回进入 Offboard 接管模式的标准三帧序列：
// SetMode(Offboard) → SetReady(true) → Drive(0, 0)。
func OffboardStartupFrames(nextSeq func() uint8) []Frame {
	return []Frame{
		ModeFrame(nextSeq(), MODE_OFFBOARD),
		ArmFrame(nextSeq(), true),
		DriveFrame(nextSeq(), 0, 0),
	}
}

// OffboardStopFrames 返回安全退出 Offboard 接管模式的标准四帧序列：
// Drive(0, 0) → System.Stop → SetReady(false) → SetMode(RC)。
func OffboardStopFrames(nextSeq func() uint8) []Frame {
	return []Frame{
		DriveFrame(nextSeq(), 0, 0),
		StopFrame(nextSeq()),
		ArmFrame(nextSeq(), false),
		ModeFrame(nextSeq(), MODE_RC),
	}
}

// OffboardHealthy 在遥测处于可驾驶的 Offboard 状态（MODE_OFFBOARD + ARMED 且无 FAILSAFE）时返回真。
func (t Telemetry) OffboardHealthy() bool {
	if t.Mode != MODE_OFFBOARD {
		return false
	}
	if t.Flags&FLAG_ARMED == 0 {
		return false
	}
	if t.Flags&FLAG_FAILSAFE != 0 {
		return false
	}
	return true
}

// Status 是 System.Status 成功响应的解码结果，对应载荷
// [result, mode, armed, level, flags(, caps_hi, caps_lo)]；其中 result 已校验为 RESULT_OK，
// flags bit4 与遥测一致为实时 IMUOK；载荷 >=7 字节时填充 Caps 并置 HasCaps=true。
type Status struct {
	Mode                Mode
	Armed, Level, Flags uint8
	Caps                Caps
	HasCaps             bool
}

// DecodeStatus 解析 System.Status 响应；非 System.Status RSP、载荷不足 5 字节或首字节不是 RESULT_OK 时返回 false。
func DecodeStatus(f Frame) (Status, bool) {
	if f.Type != TYPE_RSP || f.Dev != DEV_SYSTEM || f.Cmd != CMD_SYSTEM_STATUS ||
		f.Len < 5 || f.Payload[0] != RESULT_OK {
		return Status{}, false
	}
	st := Status{
		Mode:  Mode(f.Payload[1]),
		Armed: f.Payload[2],
		Level: f.Payload[3],
		Flags: f.Payload[4],
	}
	if f.Len >= 7 {
		st.Caps = Caps(uint16(f.Payload[5])<<8 | uint16(f.Payload[6]))
		st.HasCaps = true
	}
	return st, true
}
