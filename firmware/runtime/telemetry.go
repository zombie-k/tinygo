package runtime

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/line"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// ServoSnapshot 描述四路舵机当前上报角（0..180° 或 protocol.ANGLE_INVALID=0xFF），
// 彻底分离前轮转向 SteerDeg 与二维云台 GimbalPitchDeg。
type ServoSnapshot struct {
	SteerDeg       uint8
	SonarDeg       uint8
	GimbalYawDeg   uint8
	GimbalPitchDeg uint8
}

// BuildTelemetry 打包 24 字节 Protocol v2 紧凑遥测结构体（纯函数，零堆分配）。
func BuildTelemetry(
	st *control.State,
	in *control.Inputs,
	frame control.DriveFrame,
	speedL, speedR int16,
	odomDelta int16,
	uptimeMs uint32,
	obstacle bool,
	mailboxOvf bool,
	servos ServoSnapshot,
) protocol.Telemetry {
	var flags uint8
	if st.Armed {
		flags |= protocol.FLAG_ARMED
	}
	if st.PS2OK {
		flags |= protocol.FLAG_PS2_OK
	}
	if st.Avoid.Phase != control.AVOID_IDLE {
		flags |= protocol.FLAG_AVOIDING
	}
	if obstacle {
		flags |= protocol.FLAG_OBSTACLE
	}
	if in.IMUOK {
		flags |= protocol.FLAG_IMU_OK
	}
	if st.Line.Active {
		flags |= protocol.FLAG_LINE_ACTIVE
	}
	if st.Speed.Enabled() {
		flags |= protocol.FLAG_CLOSED_LOOP
	}
	if st.Failsafe {
		flags |= protocol.FLAG_FAILSAFE
	}

	var irMask uint8
	if in.IRLeft {
		irMask |= protocol.SENSOR_IR_LEFT
	}
	if in.IRRight {
		irMask |= protocol.SENSOR_IR_RIGHT
	}
	lineMask := line.PackMask(in.Line)

	distMM := protocol.DISTANCE_INVALID
	if in.SonarValid && in.SonarMM > 0 && in.SonarMM <= 0xFFFF {
		distMM = uint16(in.SonarMM)
	}

	var level uint8
	if st.Level > 0 {
		if st.Level > 255 {
			level = 255
		} else {
			level = uint8(st.Level)
		}
	}

	return protocol.Telemetry{
		Mode:           st.Mode,
		Flags:          flags,
		Flags2:         protocol.PackFlags2(st.Steer == control.STEER_ACKERMANN, mailboxOvf, st.Maneuver.Status),
		FailsafeReason: st.Reason,
		Throttle:       int8(frame.Throttle),
		Turn:           int8(frame.Turn),
		DistanceMM:     distMM,
		SensorBits:     protocol.PackSensorBits(irMask, lineMask),
		Level:          level,
		YawCentiDeg:    WrapYawCenti(in.YawCentiDeg),
		SpeedL:         speedL,
		SpeedR:         speedR,
		SteerDeg:       servos.SteerDeg,
		SonarDeg:       servos.SonarDeg,
		GimbalYawDeg:   servos.GimbalYawDeg,
		GimbalPitchDeg: servos.GimbalPitchDeg,
		UptimeMs16:     uint16(uptimeMs),
		OdomDelta:      odomDelta,
	}
}

// OverrideGuard 监测模式切换、非 Offboard 武装边沿或新故障边沿，触发上位机舵机覆盖自动清除。
type OverrideGuard struct {
	lastMode     control.Mode
	lastArmed    bool
	lastFailsafe bool
	lastReason   control.FailsafeReason
}

// ShouldClear 在安全边界跳变时返回 true 并更新快照。
func (g *OverrideGuard) ShouldClear(st *control.State) bool {
	clear := st.Mode != g.lastMode ||
		(st.Armed && !g.lastArmed && st.Mode != control.MODE_OFFBOARD) ||
		(st.Failsafe && (!g.lastFailsafe || g.lastReason != st.Reason))
	g.lastMode = st.Mode
	g.lastArmed = st.Armed
	g.lastFailsafe = st.Failsafe
	g.lastReason = st.Reason
	return clear
}

// ObstacleDetected 统一判定当前是否存在前向障碍。
func ObstacleDetected(f control.DriveFrame, in *control.Inputs, thresholdMM int32) bool {
	if f.Flags&control.FLAG_OBSTACLE != 0 || in.IRLeft || in.IRRight {
		return true
	}
	return in.SonarValid && in.SonarMM >= 0 && in.SonarMM < thresholdMM
}

// ClampInt16 将 int32 饱和夹紧至 int16。
func ClampInt16(v int32) int16 {
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
}

// WrapYawCenti 将累计偏航角（0.01°）环绕映射至 [-18000, +18000)，防止多圈旋转饱和锁死。
func WrapYawCenti(v int32) int16 {
	const full = 36000
	m := v % full
	if m >= 18000 {
		m -= full
	} else if m < -18000 {
		m += full
	}
	return int16(m)
}

// CountsPerSec 将单采样周期（periodMs）脉冲增量换算为 counts/s 并饱和至 int16。
func CountsPerSec(delta, periodMs int32) int16 {
	if periodMs <= 0 {
		return 0
	}
	return ClampInt16(delta * 1000 / periodMs)
}

// OLED 零分配行格式化辅助函数。

func AppendBit(dst []byte, v bool) []byte {
	if v {
		return append(dst, '1')
	}
	return append(dst, '0')
}

func AppendDistance(dst []byte, in *control.Inputs) []byte {
	if !in.SonarValid || in.SonarMM < 0 {
		return append(dst, '-', '-')
	}
	return textfmt.AppendInt32(dst, in.SonarMM)
}

func AppendLine(dst []byte, pins [5]bool) []byte {
	for _, on := range pins {
		dst = AppendBit(dst, on)
	}
	return dst
}

func ModeName(m control.Mode) string {
	switch m {
	case control.MODE_RC:
		return "RC"
	case control.MODE_AUTO_LINE:
		return "LINE"
	case control.MODE_AUTO_AVOID:
		return "AVOID"
	case control.MODE_OFFBOARD:
		return "OFFB"
	default:
		return "?"
	}
}

func ArmedName(armed bool) string {
	if armed {
		return "ARMED"
	}
	return "DISARMED"
}

func AvoidName(p control.AvoidPhase) string {
	switch p {
	case control.AVOID_IDLE:
		return "Idle"
	case control.AVOID_STOPPING:
		return "Stop"
	case control.AVOID_SCAN_SET:
		return "Set"
	case control.AVOID_SCAN_SETTLE:
		return "Stl"
	case control.AVOID_SCAN_SAMPLE:
		return "Smp"
	case control.AVOID_CHOOSE:
		return "Cho"
	case control.AVOID_TURN:
		return "Turn"
	case control.AVOID_COOLDOWN:
		return "Cool"
	default:
		return "?"
	}
}

func ReasonName(r control.FailsafeReason) string {
	switch r {
	case control.FAILSAFE_NONE:
		return "None"
	case control.FAILSAFE_DISARMED:
		return "Disarm"
	case control.FAILSAFE_PS2_LOST:
		return "PS2Lost"
	case control.FAILSAFE_LINK_LOST:
		return "LinkLost"
	case control.FAILSAFE_MODE_CHANGE:
		return "ModeChg"
	case control.FAILSAFE_STALL:
		return "Stall"
	default:
		return "?"
	}
}
