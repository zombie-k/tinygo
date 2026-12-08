// Package hostlink 解析上位机协议帧，把结果放进 Assign。
// 例程只轮询 Poll，然后读字段；不跑整车状态机。
//
// 桌面端「启用 UART 驾驶」会先 SetMode(MODE_OFFBOARD) 再 SetReady(1)，
// 之后周期发送 Drive 或 Wheel。未武装时驾驶命令回 NOT_ARMED，与固件一致。
package hostlink

import (
	"machine"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

// 驾驶命令超过此时长没有续期就失效，例程回到本地手柄。
const DriveHoldMs int64 = 500

// Assign 是上位机最近一次成功写入的控制量。零值表示还没收到。
// Drive/Wheel 用 *AtMs 判断是否仍新鲜；舵机角度一直保持到下一条命令。
type Assign struct {
	Armed bool
	Mode  protocol.Mode
	Level uint8

	Throttle int8
	Turn     int8
	driveMs  int64

	Left    int8
	Right   int8
	wheelMs int64

	SteerAngle   uint8
	steerAngleOk bool
	SteerPulseUs uint16
	steerPulseOk bool
	steerCenter  bool

	SonarAngle   uint8
	sonarAngleOk bool

	LineKp, LineKi, LineKd    int16
	linePIDOk                 bool
	SpeedKp, SpeedKi, SpeedKd int16
	speedPIDOk                bool
	ClosedLoop                bool
	closedLoopOk              bool
	MaxPulsesL, MaxPulsesR    uint16
	maxPulsesOk               bool
	TelemetryOn               bool
	YawReset                  bool

	telemSeq uint8
	telemMs  int64
}

var (
	State = Assign{TelemetryOn: true}
	dec   protocol.Decoder
	tx    [protocol.MAX_FRAME]byte
)

// Report 是例程这一拍真正在用的量，供上位机状态栏显示。
// DistanceMM 用 0xFFFF 表示这次没有测距。
type Report struct {
	Armed          bool
	PS2OK          bool
	Throttle, Turn int8
	DistanceMM     uint16
	Left, Right    int16
}

// SendReport 按 100ms 发一帧 System.Telemetry。上位机关了遥测则不再发。
func SendReport(uart *machine.UART, nowMs int64, r Report) {
	if uart == nil || !State.TelemetryOn {
		return
	}
	if State.telemMs != 0 && nowMs-State.telemMs < 100 {
		return
	}
	State.telemMs = nowMs
	var flags uint8
	if r.Armed {
		flags |= 1 << 0
	}
	if r.PS2OK {
		flags |= 1 << 1
	}
	if State.Mode == protocol.MODE_OFFBOARD {
		flags |= protocol.FLAG_LINK
	}
	f := protocol.EncodeTelemetry(protocol.Telemetry{
		Mode:       State.Mode,
		Flags:      flags,
		Throttle:   r.Throttle,
		Turn:       r.Turn,
		DistanceMM: r.DistanceMM,
		YawCenti:   0,
		EncL:       r.Left,
		EncR:       r.Right,
		Level:      State.Level,
		PitchDeg:   protocol.ANGLE_INVALID,
		YawDeg:     protocol.ANGLE_INVALID,
		SonarDeg:   protocol.ANGLE_INVALID,
	}, State.telemSeq)
	State.telemSeq++
	n := protocol.Encode(f, tx[:])
	if n > 0 {
		_, _ = uart.Write(tx[:n])
	}
}

// Poll 读尽当前 UART 缓冲里的请求帧，更新 State，并回写响应。
func Poll(uart *machine.UART, nowMs int64) {
	if uart == nil {
		return
	}
	for uart.Buffered() > 0 {
		b, err := uart.ReadByte()
		if err != nil {
			return
		}
		f, ok := dec.Feed(b)
		if !ok || f.Type != protocol.TYPE_REQ {
			continue
		}
		apply(uart, f, nowMs)
	}
}

// DriveFresh 在武装且 Hold 窗口内返回油门/转向。
func (a *Assign) DriveFresh(nowMs int64) (thr, turn int16, ok bool) {
	if !a.Armed || a.driveMs == 0 || nowMs-a.driveMs > DriveHoldMs {
		return 0, 0, false
	}
	return int16(a.Throttle), int16(a.Turn), true
}

// WheelFresh 在武装且 Hold 窗口内返回左右轮速度。
func (a *Assign) WheelFresh(nowMs int64) (left, right int16, ok bool) {
	if !a.Armed || a.wheelMs == 0 || nowMs-a.wheelMs > DriveHoldMs {
		return 0, 0, false
	}
	return int16(a.Left), int16(a.Right), true
}

func (a *Assign) SteerAngleSet() (uint8, bool)  { return a.SteerAngle, a.steerAngleOk }
func (a *Assign) SteerPulseSet() (uint16, bool) { return a.SteerPulseUs, a.steerPulseOk }

// TakeSteerCenter 消费一次回中请求。
func (a *Assign) TakeSteerCenter() bool {
	ok := a.steerCenter
	a.steerCenter = false
	return ok
}

func (a *Assign) SonarAngleSet() (uint8, bool) { return a.SonarAngle, a.sonarAngleOk }

func (a *Assign) TakeYawReset() bool {
	ok := a.YawReset
	a.YawReset = false
	return ok
}

func apply(uart *machine.UART, f protocol.Frame, nowMs int64) {
	p := f.Payload[:f.Len]
	switch f.Dev {
	case protocol.DEV_SYSTEM:
		applySystem(uart, f, p)
	case protocol.DEV_CHASSIS:
		applyChassis(uart, f, p, nowMs)
	case protocol.DEV_STEERING:
		applySteering(uart, f, p)
	case protocol.DEV_SONAR:
		applySonar(uart, f, p)
	default:
		reply(uart, f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func applySystem(uart *machine.UART, f protocol.Frame, p []byte) {
	switch f.Cmd {
	case protocol.CMD_SYSTEM_PING:
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_SYSTEM_STOP:
		State.Armed = false
		State.driveMs = 0
		State.wheelMs = 0
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_SYSTEM_STATUS:
		var s [5]byte
		s[0] = protocol.RESULT_OK
		s[1] = byte(State.Mode)
		if State.Armed {
			s[2] = 1
			s[4] |= protocol.FLAG_ARMED
		}
		if State.Mode == protocol.MODE_OFFBOARD {
			s[4] |= protocol.FLAG_LINK
		}
		s[3] = State.Level
		replyPayload(uart, f, s[:])
	case protocol.CMD_SYSTEM_SET_MODE:
		if len(p) < 1 || p[0] > byte(protocol.MODE_OFFBOARD) {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.Mode = protocol.Mode(p[0])
		State.Armed = false
		State.driveMs = 0
		State.wheelMs = 0
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_SYSTEM_SET_READY:
		if len(p) < 1 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		switch p[0] {
		case 1:
			if State.Mode != protocol.MODE_OFFBOARD {
				reply(uart, f, protocol.RESULT_NOT_ARMED)
				return
			}
			State.Armed = true
			reply(uart, f, protocol.RESULT_OK)
		case 0:
			State.Armed = false
			State.driveMs = 0
			State.wheelMs = 0
			reply(uart, f, protocol.RESULT_OK)
		default:
			reply(uart, f, protocol.RESULT_BAD_PARAM)
		}
	case protocol.CMD_SYSTEM_SET_TELEMETRY:
		if len(p) < 1 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.TelemetryOn = p[0] != 0
		reply(uart, f, protocol.RESULT_OK)
	default:
		reply(uart, f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func applyChassis(uart *machine.UART, f protocol.Frame, p []byte, nowMs int64) {
	switch f.Cmd {
	case protocol.CMD_CHASSIS_STOP:
		State.Armed = false
		State.driveMs = 0
		State.wheelMs = 0
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_DRIVE:
		if len(p) < 2 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !State.Armed {
			reply(uart, f, protocol.RESULT_NOT_ARMED)
			return
		}
		State.Throttle = int8(p[0])
		State.Turn = int8(p[1])
		State.driveMs = nowMs
		State.wheelMs = 0
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_WHEEL:
		if len(p) < 2 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !State.Armed {
			reply(uart, f, protocol.RESULT_NOT_ARMED)
			return
		}
		State.Left = int8(p[0])
		State.Right = int8(p[1])
		State.wheelMs = nowMs
		State.driveMs = 0
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_LEVEL:
		if len(p) < 1 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.Level = p[0]
		if State.Level > 100 {
			State.Level = 100
		}
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_PID:
		if !takePID(p, &State.LineKp, &State.LineKi, &State.LineKd) {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.linePIDOk = true
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_SPEED_PID:
		if !takePID(p, &State.SpeedKp, &State.SpeedKi, &State.SpeedKd) {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.speedPIDOk = true
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_CLOSED_LOOP:
		if len(p) < 1 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.ClosedLoop = p[0] != 0
		State.closedLoopOk = true
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_MAX_PULSES:
		if len(p) < 4 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.MaxPulsesL = u16be(p[0], p[1])
		State.MaxPulsesR = u16be(p[2], p[3])
		State.maxPulsesOk = true
		reply(uart, f, protocol.RESULT_OK)
	default:
		reply(uart, f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func applySteering(uart *machine.UART, f protocol.Frame, p []byte) {
	switch f.Cmd {
	case protocol.CMD_STEERING_ANGLE:
		if len(p) < 1 || p[0] > 180 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.SteerAngle = p[0]
		State.steerAngleOk = true
		State.steerPulseOk = false
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_PULSE:
		if len(p) < 2 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.SteerPulseUs = u16be(p[0], p[1])
		State.steerPulseOk = true
		State.steerAngleOk = false
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_CENTER:
		State.steerCenter = true
		State.steerAngleOk = false
		State.steerPulseOk = false
		reply(uart, f, protocol.RESULT_OK)
	default:
		reply(uart, f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func applySonar(uart *machine.UART, f protocol.Frame, p []byte) {
	switch f.Cmd {
	case protocol.CMD_SONAR_SET_SERVO:
		if len(p) < 1 || p[0] > 180 {
			reply(uart, f, protocol.RESULT_BAD_PARAM)
			return
		}
		State.SonarAngle = p[0]
		State.sonarAngleOk = true
		reply(uart, f, protocol.RESULT_OK)
	case protocol.CMD_SONAR_READ:
		reply(uart, f, protocol.RESULT_OK)
	default:
		reply(uart, f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func takePID(p []byte, kp, ki, kd *int16) bool {
	if len(p) < 6 {
		return false
	}
	*kp = i16be(p[0], p[1])
	*ki = i16be(p[2], p[3])
	*kd = i16be(p[4], p[5])
	return true
}

func reply(uart *machine.UART, req protocol.Frame, code uint8) {
	replyPayload(uart, req, []byte{code})
}

func replyPayload(uart *machine.UART, req protocol.Frame, payload []byte) {
	rsp := protocol.NewFrame(protocol.TYPE_RSP, req.Dev, req.Cmd, req.Seq, payload)
	n := protocol.Encode(rsp, tx[:])
	if n > 0 {
		_, _ = uart.Write(tx[:n])
	}
}

func u16be(hi, lo byte) uint16 { return uint16(hi)<<8 | uint16(lo) }

func i16be(hi, lo byte) int16 { return int16(u16be(hi, lo)) }
