package protocol

import "errors"

var (
	// ErrAngleOutOfRange 表示舵机角度超出 0..180° 物理范围。
	ErrAngleOutOfRange = errors.New("protocol: angle out of range 0..180")
	// ErrUnsupportedChannel 表示不支持的舵机通道号。
	ErrUnsupportedChannel = errors.New("protocol: unsupported servo channel")
)

func putBEU16(dst []byte, u uint16) {
	dst[0] = byte(u >> 8)
	dst[1] = byte(u)
}

func putBE16(dst []byte, v int16) {
	putBEU16(dst, uint16(v))
}

func putBE32(dst []byte, v int32) {
	u := uint32(v)
	dst[0] = byte(u >> 24)
	dst[1] = byte(u >> 16)
	dst[2] = byte(u >> 8)
	dst[3] = byte(u)
}

func getBEU16(src []byte) uint16 {
	return uint16(src[0])<<8 | uint16(src[1])
}

func getBE16(src []byte) int16 {
	return int16(getBEU16(src))
}

func getBE32(src []byte) int32 {
	u := uint32(src[0])<<24 | uint32(src[1])<<16 | uint32(src[2])<<8 | uint32(src[3])
	return int32(u)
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

// StopFrame 构造 System.Stop：最高优先级急停，固件立即停车并锁存 DISARMED。
func StopFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_STOP, seq, nil)
}

// PingFrame 构造 System.Ping（只读探活）。
func PingFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, seq, nil)
}

// StatusFrame 构造 System.Status（只读查询）；v2 成功响应固定 7 字节：
// [result, mode, armed, level, flags, caps_hi, caps_lo]。
func StatusFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_STATUS, seq, nil)
}

// ModeFrame 构造 System.SetMode（MODE_RC..MODE_OFFBOARD）。
func ModeFrame(seq uint8, mode Mode) Frame {
	var p [1]byte
	p[0] = byte(mode)
	return NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_SET_MODE, seq, p[:])
}

// ArmFrame 构造 System.SetReady：armed=true 仅在 Offboard 模式内受理；armed=false 任意状态受理。
func ArmFrame(seq uint8, armed bool) Frame {
	return boolFrame(DEV_SYSTEM, CMD_SYSTEM_SET_READY, seq, armed)
}

// TelemetryEnableFrame 构造 System.SetTelemetry（启停 10Hz 遥测推送）。
func TelemetryEnableFrame(seq uint8, enabled bool) Frame {
	return boolFrame(DEV_SYSTEM, CMD_SYSTEM_SET_TELEMETRY, seq, enabled)
}

// DriveFrame 构造 Chassis.Drive：throttle/turn 为 int8 百分比（-100..+100 %）。
func DriveFrame(seq uint8, throttle, turn int8) Frame {
	var p [2]byte
	p[0] = byte(throttle)
	p[1] = byte(turn)
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, seq, p[:])
}

// WheelFrame 构造 Chassis.Wheel：left/right 为 int8 百分比（-100..+100 %）。
func WheelFrame(seq uint8, left, right int8) Frame {
	var p [2]byte
	p[0] = byte(left)
	p[1] = byte(right)
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_WHEEL, seq, p[:])
}

// LinePIDFrame 构造 Chassis.SetLinePID：Kp/Ki/Kd 均按浮点增益 ×1000 编码为大端 int16。
func LinePIDFrame(seq uint8, kp, ki, kd int16) Frame {
	return be16x3Frame(DEV_CHASSIS, CMD_CHASSIS_SET_LINE_PID, seq, kp, ki, kd)
}

// LevelFrame 构造 Chassis.SetLevel（速度档 0..90 %，固件按 MaxLevel 夹紧）。
func LevelFrame(seq, level uint8) Frame {
	var p [1]byte
	p[0] = level
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_SET_LEVEL, seq, p[:])
}

// SpeedPIDFrame 构造 Chassis.SetSpeedPID：速度环 Kp/Ki/Kd（×1000，大端 int16）。
func SpeedPIDFrame(seq uint8, kp, ki, kd int16) Frame {
	return be16x3Frame(DEV_CHASSIS, CMD_CHASSIS_SET_SPEED_PID, seq, kp, ki, kd)
}

// ClosedLoopFrame 构造 Chassis.SetClosedLoop（启停编码器速度闭环）。
func ClosedLoopFrame(seq uint8, enabled bool) Frame {
	return boolFrame(DEV_CHASSIS, CMD_CHASSIS_SET_CLOSED_LOOP, seq, enabled)
}

// MaxPulsesFrame 构造 Chassis.SetMaxPulses：左右轮满速 50ms 编码器脉冲数（大端 u16，须 >0）。
func MaxPulsesFrame(seq uint8, left, right uint16) Frame {
	var p [4]byte
	putBEU16(p[0:], left)
	putBEU16(p[2:], right)
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_SET_MAX_PULSES, seq, p[:])
}

// HeadingPIDFrame 构造 Chassis.SetHeadingPID：航向保持 Kp/Ki（×1000）与死区（0.01°）。
func HeadingPIDFrame(seq uint8, kp, ki, deadbandCentiDeg int16) Frame {
	return be16x3Frame(DEV_CHASSIS, CMD_CHASSIS_SET_HEADING_PID, seq, kp, ki, deadbandCentiDeg)
}

// SteerStrategyFrame 构造 Chassis.SetSteerStrategy：false=差速(AR)，true=阿克曼(AK)。
func SteerStrategyFrame(seq uint8, ackermann bool) Frame {
	return boolFrame(DEV_CHASSIS, CMD_CHASSIS_SET_STEER_STRATEGY, seq, ackermann)
}

// TurnAngleFrame 构造 Chassis.TurnAngle（5 字节载荷，本地 100Hz IMU 闭环定角旋转）：
//
//	[0..1] i16 BE  deltaCentiDeg  目标相对转角（0.01°，CCW 为正）
//	[2]    u8      maxSpeedPct    最大旋转速度百分比（0..100 %）
//	[3..4] u16 BE  timeoutMs      单调安全超时（ms）
func TurnAngleFrame(seq uint8, deltaCentiDeg int16, maxSpeedPct uint8, timeoutMs uint16) Frame {
	var p [5]byte
	putBE16(p[0:], deltaCentiDeg)
	p[2] = maxSpeedPct
	putBEU16(p[3:], timeoutMs)
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_TURN_ANGLE, seq, p[:])
}

// DecodeTurnAngle 解析 CMD_CHASSIS_TURN_ANGLE 的 5 字节载荷。
func DecodeTurnAngle(payload []byte) (deltaCentiDeg int16, maxSpeedPct uint8, timeoutMs uint16, ok bool) {
	if len(payload) != 5 {
		return 0, 0, 0, false
	}
	return getBE16(payload[0:]), payload[2], getBEU16(payload[3:]), true
}

// DriveDistFrame 构造 Chassis.DriveDist（8 字节载荷，本地 100Hz 编码器闭环定距直行）：
//
//	[0..3] i32 BE  distPulses     目标位移（平均编码器脉冲数，正向为前进，负向为后退）
//	[4]    u8      maxSpeedPct    最大巡航速度百分比（0..100 %）
//	[5]    u8      flags          bit0 = DRIVE_DIST_HOLD_HEADING（启用 IMU 航向保持）
//	[6..7] u16 BE  timeoutMs      单调安全超时（ms）
func DriveDistFrame(seq uint8, distPulses int32, maxSpeedPct uint8, holdHeading bool, timeoutMs uint16) Frame {
	var p [8]byte
	putBE32(p[0:], distPulses)
	p[4] = maxSpeedPct
	if holdHeading {
		p[5] = DRIVE_DIST_HOLD_HEADING
	}
	putBEU16(p[6:], timeoutMs)
	return NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE_DIST, seq, p[:])
}

// DecodeDriveDist 解析 CMD_CHASSIS_DRIVE_DIST 的 8 字节载荷。
func DecodeDriveDist(payload []byte) (distPulses int32, maxSpeedPct uint8, flags uint8, timeoutMs uint16, ok bool) {
	if len(payload) != 8 {
		return 0, 0, 0, 0, false
	}
	return getBE32(payload[0:]), payload[4], payload[5], getBEU16(payload[6:]), true
}

// SteeringCenterFrame 构造 Steering.Center（转向舵机与云台回中）。
func SteeringCenterFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_CENTER, seq, nil)
}

// ResetYawFrame 构造 IMU.ResetYaw（清零 IMU 偏航角积分）。
func ResetYawFrame(seq uint8) Frame {
	return NewFrame(TYPE_REQ, DEV_IMU, CMD_IMU_RESET_YAW, seq, nil)
}

// ServoAngleFrame 构造单通道舵机角度请求：ch0 = 前轮转向（DEV_STEERING），
// ch1 = 声呐扫描（DEV_SONAR），角度范围 0..180°。二维云台统一走 GimbalFrame。
func ServoAngleFrame(seq, ch, angle uint8) (Frame, error) {
	if angle > 180 {
		return Frame{}, ErrAngleOutOfRange
	}
	var p [1]byte
	p[0] = angle
	switch ch {
	case 0:
		return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_SET_ANGLE, seq, p[:]), nil
	case 1:
		return NewFrame(TYPE_REQ, DEV_SONAR, CMD_SONAR_SET_SERVO, seq, p[:]), nil
	default:
		return Frame{}, ErrUnsupportedChannel
	}
}

// GimbalFrame 将俯仰与水平角饱和夹紧至 0..180° 后构造双轴云台原子帧（CMD_STEERING_SET_GIMBAL）。
func GimbalFrame(seq uint8, pitch, yaw int) Frame {
	var p [2]byte
	p[0] = clampAngleDeg(pitch)
	p[1] = clampAngleDeg(yaw)
	return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_SET_GIMBAL, seq, p[:])
}

// ServoPulseFrame 构造单通道舵机脉宽请求（µs，大端 u16）：ch0 = 转向，ch1 = 声呐。
func ServoPulseFrame(seq, ch uint8, us uint16) (Frame, error) {
	var p [2]byte
	putBEU16(p[:], us)
	switch ch {
	case 0:
		return NewFrame(TYPE_REQ, DEV_STEERING, CMD_STEERING_SET_PULSE, seq, p[:]), nil
	case 1:
		return NewFrame(TYPE_REQ, DEV_SONAR, CMD_SONAR_SET_PULSE, seq, p[:]), nil
	default:
		return Frame{}, ErrUnsupportedChannel
	}
}

// OffboardStartupFrames 返回进入 Offboard 接管模式的标准三帧序列：
// SetMode(Offboard) -> SetReady(true) -> Drive(0, 0)。
func OffboardStartupFrames(nextSeq func() uint8) []Frame {
	return []Frame{
		ModeFrame(nextSeq(), MODE_OFFBOARD),
		ArmFrame(nextSeq(), true),
		DriveFrame(nextSeq(), 0, 0),
	}
}

// OffboardStopFrames 返回安全退出 Offboard 接管模式的标准四帧序列：
// Drive(0, 0) -> System.Stop -> SetReady(false) -> SetMode(RC)。
func OffboardStopFrames(nextSeq func() uint8) []Frame {
	return []Frame{
		DriveFrame(nextSeq(), 0, 0),
		StopFrame(nextSeq()),
		ArmFrame(nextSeq(), false),
		ModeFrame(nextSeq(), MODE_RC),
	}
}

// Status 是 Protocol v2 System.Status 成功响应的解码结果（固定 7 字节载荷）：
// [result, mode, armed, level, flags, caps_hi, caps_lo]。
type Status struct {
	Mode                Mode
	Armed, Level, Flags uint8
	Caps                Caps
}

// DecodeStatus 解析 System.Status 响应；非 System.Status RSP、载荷不足 7 字节或首字节非 RESULT_OK 返回 false。
func DecodeStatus(f Frame) (Status, bool) {
	if f.Type != TYPE_RSP || f.Dev != DEV_SYSTEM || f.Cmd != CMD_SYSTEM_STATUS ||
		f.Len != 7 || Result(f.Payload[0]) != RESULT_OK {
		return Status{}, false
	}
	return Status{
		Mode:  Mode(f.Payload[1]),
		Armed: f.Payload[2],
		Level: f.Payload[3],
		Flags: f.Payload[4],
		Caps:  Caps(getBEU16(f.Payload[5:7])),
	}, true
}
