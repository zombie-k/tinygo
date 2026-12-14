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

	TelemetryOn bool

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

func disarm() {
	State.Armed = false
	State.driveMs = 0
	State.wheelMs = 0
}

func apply(uart *machine.UART, f protocol.Frame, nowMs int64) {
	p := f.Payload[:f.Len]
	if f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_SYSTEM_STATUS {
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
		return
	}
	var code uint8
	switch f.Dev {
	case protocol.DEV_SYSTEM:
		code = applySystem(f.Cmd, p)
	case protocol.DEV_CHASSIS:
		code = applyChassis(f.Cmd, p, nowMs)
	case protocol.DEV_STEERING:
		code = applySteering(f.Cmd, p)
	case protocol.DEV_SONAR:
		code = applySonar(f.Cmd, p)
	default:
		code = protocol.RESULT_UNKNOWN_CMD
	}
	rsp := [1]byte{code}
	replyPayload(uart, f, rsp[:])
}

func applySystem(cmd uint8, p []byte) uint8 {
	switch cmd {
	case protocol.CMD_SYSTEM_PING:
		return protocol.RESULT_OK
	case protocol.CMD_SYSTEM_STOP:
		disarm()
		return protocol.RESULT_OK
	case protocol.CMD_SYSTEM_SET_MODE:
		if len(p) < 1 || p[0] > byte(protocol.MODE_OFFBOARD) {
			return protocol.RESULT_BAD_PARAM
		}
		State.Mode = protocol.Mode(p[0])
		disarm()
		return protocol.RESULT_OK
	case protocol.CMD_SYSTEM_SET_READY:
		if len(p) < 1 {
			return protocol.RESULT_BAD_PARAM
		}
		switch p[0] {
		case 1:
			if State.Mode != protocol.MODE_OFFBOARD {
				return protocol.RESULT_NOT_ARMED
			}
			State.Armed = true
			return protocol.RESULT_OK
		case 0:
			disarm()
			return protocol.RESULT_OK
		default:
			return protocol.RESULT_BAD_PARAM
		}
	case protocol.CMD_SYSTEM_SET_TELEMETRY:
		if len(p) < 1 {
			return protocol.RESULT_BAD_PARAM
		}
		State.TelemetryOn = p[0] != 0
		return protocol.RESULT_OK
	default:
		return protocol.RESULT_UNKNOWN_CMD
	}
}

func applyChassis(cmd uint8, p []byte, nowMs int64) uint8 {
	switch cmd {
	case protocol.CMD_CHASSIS_STOP:
		disarm()
		return protocol.RESULT_OK
	case protocol.CMD_CHASSIS_DRIVE:
		if len(p) < 2 {
			return protocol.RESULT_BAD_PARAM
		}
		if !State.Armed {
			return protocol.RESULT_NOT_ARMED
		}
		State.Throttle = int8(p[0])
		State.Turn = int8(p[1])
		State.driveMs = nowMs
		State.wheelMs = 0
		return protocol.RESULT_OK
	case protocol.CMD_CHASSIS_WHEEL:
		if len(p) < 2 {
			return protocol.RESULT_BAD_PARAM
		}
		if !State.Armed {
			return protocol.RESULT_NOT_ARMED
		}
		State.Left = int8(p[0])
		State.Right = int8(p[1])
		State.wheelMs = nowMs
		State.driveMs = 0
		return protocol.RESULT_OK
	case protocol.CMD_CHASSIS_SET_LEVEL:
		if len(p) < 1 {
			return protocol.RESULT_BAD_PARAM
		}
		State.Level = p[0]
		if State.Level > 100 {
			State.Level = 100
		}
		return protocol.RESULT_OK
	case protocol.CMD_CHASSIS_SET_PID, protocol.CMD_CHASSIS_SET_SPEED_PID:
		if len(p) < 6 {
			return protocol.RESULT_BAD_PARAM
		}
		return protocol.RESULT_OK
	case protocol.CMD_CHASSIS_SET_CLOSED_LOOP:
		if len(p) < 1 {
			return protocol.RESULT_BAD_PARAM
		}
		return protocol.RESULT_OK
	case protocol.CMD_CHASSIS_SET_MAX_PULSES:
		if len(p) < 4 {
			return protocol.RESULT_BAD_PARAM
		}
		return protocol.RESULT_OK
	default:
		return protocol.RESULT_UNKNOWN_CMD
	}
}

func applySteering(cmd uint8, p []byte) uint8 {
	switch cmd {
	case protocol.CMD_STEERING_ANGLE:
		if len(p) < 1 || p[0] > 180 {
			return protocol.RESULT_BAD_PARAM
		}
		State.SteerAngle = p[0]
		State.steerAngleOk = true
		State.steerPulseOk = false
		return protocol.RESULT_OK
	case protocol.CMD_STEERING_PULSE:
		if len(p) < 2 {
			return protocol.RESULT_BAD_PARAM
		}
		State.SteerPulseUs = u16be(p[0], p[1])
		State.steerPulseOk = true
		State.steerAngleOk = false
		return protocol.RESULT_OK
	case protocol.CMD_STEERING_CENTER:
		State.steerCenter = true
		State.steerAngleOk = false
		State.steerPulseOk = false
		return protocol.RESULT_OK
	default:
		return protocol.RESULT_UNKNOWN_CMD
	}
}

func applySonar(cmd uint8, p []byte) uint8 {
	switch cmd {
	case protocol.CMD_SONAR_SET_SERVO:
		if len(p) < 1 || p[0] > 180 {
			return protocol.RESULT_BAD_PARAM
		}
		State.SonarAngle = p[0]
		State.sonarAngleOk = true
		return protocol.RESULT_OK
	case protocol.CMD_SONAR_READ:
		return protocol.RESULT_OK
	default:
		return protocol.RESULT_UNKNOWN_CMD
	}
}

func replyPayload(uart *machine.UART, req protocol.Frame, payload []byte) {
	rsp := protocol.NewFrame(protocol.TYPE_RSP, req.Dev, req.Cmd, req.Seq, payload)
	n := protocol.Encode(rsp, tx[:])
	if n > 0 {
		_, _ = uart.Write(tx[:n])
	}
}

func u16be(hi, lo byte) uint16 { return uint16(hi)<<8 | uint16(lo) }
