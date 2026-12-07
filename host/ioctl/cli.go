package main

import (
	"errors"
	"fmt"
	"strconv"
	"strings"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// USAGE 是 ioctl 的命令行清单文本；注意 arm 1 必须先 mode offboard。
const USAGE = `commands:
  stop
  ping
  status
  drive <throttle> <turn>      throttle/turn -100..100
  wheel <left> <right>         wheel speeds -100..100
  mode rc|auto-line|auto-avoid|offboard  (aliases: manual|line|avoid|auto|link)
  arm 0|1                      arm only works after entering Offboard
  pid <kp> <ki> <kd>           line PID, gains scaled by 1000 (int16)
  speedpid <kp> <ki> <kd>      encoder speed-loop PID, gains scaled by 1000
  closedloop <0|1>             1=closed-loop speed control, 0=open-loop
  maxpulses <l> <r>            full-speed encoder pulses per 50ms (>0)
  level <0-255>
  servo <ch> <angle>           ch 0=steering, 1=sonar; angle 0..180
  servo-pulse <ch> <us>        ch 0=steering; pulse width in MICROSECONDS
  sonar`

// parseCommand 把 CLI 单词序列转成 protocol.Frame 请求帧。
func parseCommand(words []string, seq uint8) (protocol.Frame, error) {
	if len(words) == 0 {
		return protocol.Frame{}, errors.New("missing command")
	}
	name, args := words[0], words[1:]
	switch name {
	case "stop":
		if err := exact(args, 0, "stop"); err != nil {
			return protocol.Frame{}, err
		}
		return protocol.StopFrame(seq), nil
	case "ping":
		if err := exact(args, 0, "ping"); err != nil {
			return protocol.Frame{}, err
		}
		return protocol.PingFrame(seq), nil
	case "status":
		if err := exact(args, 0, "status"); err != nil {
			return protocol.Frame{}, err
		}
		return protocol.StatusFrame(seq), nil
	case "sonar":
		if err := exact(args, 0, "sonar"); err != nil {
			return protocol.Frame{}, err
		}
		return protocol.SonarFrame(seq), nil
	case "drive":
		if err := exact(args, 2, "drive <throttle> <turn>"); err != nil {
			return protocol.Frame{}, err
		}
		t, err := parseInt(args[0], -100, 100)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("throttle: %v", err)
		}
		r, err := parseInt(args[1], -100, 100)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("turn: %v", err)
		}
		return protocol.DriveFrame(seq, int8(t), int8(r)), nil
	case "wheel":
		if err := exact(args, 2, "wheel <left> <right>"); err != nil {
			return protocol.Frame{}, err
		}
		l, err := parseInt(args[0], -100, 100)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("left: %v", err)
		}
		r, err := parseInt(args[1], -100, 100)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("right: %v", err)
		}
		return protocol.WheelFrame(seq, int8(l), int8(r)), nil
	case "mode":
		if err := exact(args, 1, "mode rc|auto-line|auto-avoid|offboard"); err != nil {
			return protocol.Frame{}, err
		}
		var mode protocol.Mode
		switch args[0] {
		case "rc", "manual":
			mode = protocol.MODE_RC
		case "auto-line", "line":
			mode = protocol.MODE_AUTO_LINE
		case "auto-avoid", "avoid", "auto":
			mode = protocol.MODE_AUTO_AVOID
		case "offboard", "link":
			mode = protocol.MODE_OFFBOARD
		default:
			return protocol.Frame{}, fmt.Errorf("unknown mode %q", args[0])
		}
		return protocol.ModeFrame(seq, mode), nil
	case "arm":
		if err := exact(args, 1, "arm 0|1"); err != nil {
			return protocol.Frame{}, err
		}
		switch args[0] {
		case "0":
			return protocol.ArmFrame(seq, false), nil
		case "1":
			return protocol.ArmFrame(seq, true), nil
		default:
			return protocol.Frame{}, fmt.Errorf("arm expects 0 or 1, got %q", args[0])
		}
	case "pid":
		if err := exact(args, 3, "pid <kp> <ki> <kd>"); err != nil {
			return protocol.Frame{}, err
		}
		var g [3]int16
		for i, label := range []string{"kp", "ki", "kd"} {
			v, err := parseInt(args[i], -32768, 32767)
			if err != nil {
				return protocol.Frame{}, fmt.Errorf("%s: %v", label, err)
			}
			g[i] = int16(v)
		}
		return protocol.PIDFrame(seq, g[0], g[1], g[2]), nil
	case "speedpid":
		if err := exact(args, 3, "speedpid <kp> <ki> <kd>"); err != nil {
			return protocol.Frame{}, err
		}
		var g [3]int16
		for i, label := range []string{"kp", "ki", "kd"} {
			v, err := parseInt(args[i], -32768, 32767)
			if err != nil {
				return protocol.Frame{}, fmt.Errorf("%s: %v", label, err)
			}
			g[i] = int16(v)
		}
		return protocol.SpeedPIDFrame(seq, g[0], g[1], g[2]), nil
	case "closedloop":
		if err := exact(args, 1, "closedloop 0|1"); err != nil {
			return protocol.Frame{}, err
		}
		switch args[0] {
		case "0":
			return protocol.ClosedLoopFrame(seq, false), nil
		case "1":
			return protocol.ClosedLoopFrame(seq, true), nil
		default:
			return protocol.Frame{}, fmt.Errorf("closedloop expects 0 or 1, got %q", args[0])
		}
	case "maxpulses":
		if err := exact(args, 2, "maxpulses <left> <right>"); err != nil {
			return protocol.Frame{}, err
		}
		l, err := parseInt(args[0], 1, 65535)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("left: %v", err)
		}
		r, err := parseInt(args[1], 1, 65535)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("right: %v", err)
		}
		return protocol.MaxPulsesFrame(seq, uint16(l), uint16(r)), nil
	case "level":
		if err := exact(args, 1, "level <0-255>"); err != nil {
			return protocol.Frame{}, err
		}
		lv, err := parseInt(args[0], 0, 255)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("level: %v", err)
		}
		return protocol.LevelFrame(seq, uint8(lv)), nil
	case "servo":
		if err := exact(args, 2, "servo <ch> <angle>"); err != nil {
			return protocol.Frame{}, err
		}
		ch, err := parseInt(args[0], 0, 255)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("channel: %v", err)
		}
		angle, err := parseInt(args[1], 0, 180)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("angle: %v", err)
		}
		return protocol.ServoAngleFrame(seq, uint8(ch), uint8(angle))
	case "servo-pulse":
		if err := exact(args, 2, "servo-pulse <ch> <us>"); err != nil {
			return protocol.Frame{}, err
		}
		ch, err := parseInt(args[0], 0, 255)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("channel: %v", err)
		}
		us, err := parseInt(args[1], 0, 65535)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("pulse: %v", err)
		}
		return protocol.ServoPulseFrame(seq, uint8(ch), uint16(us))
	default:
		return protocol.Frame{}, fmt.Errorf("unknown command %q", name)
	}
}

func resultName(code uint8) string {
	switch code {
	case protocol.RESULT_OK:
		return "OK"
	case protocol.RESULT_BAD_FRAME:
		return "BAD_FRAME"
	case protocol.RESULT_UNKNOWN_CMD:
		return "UNKNOWN_CMD"
	case protocol.RESULT_BAD_PARAM:
		return "BAD_PARAM"
	case protocol.RESULT_BUSY:
		return "BUSY"
	case protocol.RESULT_NOT_ARMED:
		return "NOT_ARMED"
	case protocol.RESULT_UNSUPPORTED:
		return "UNSUPPORTED"
	default:
		return "UNKNOWN(" + textfmt.Itoa(int(code)) + ")"
	}
}

func modeName(mode protocol.Mode) string {
	switch mode {
	case protocol.MODE_RC:
		return "rc"
	case protocol.MODE_AUTO_LINE:
		return "auto-line"
	case protocol.MODE_AUTO_AVOID:
		return "auto-avoid"
	case protocol.MODE_OFFBOARD:
		return "offboard"
	default:
		return "mode(" + textfmt.Itoa(int(mode)) + ")"
	}
}

func flagNames(flags uint8) string {
	return formatFlagNames(flags, "imu")
}

func statusFlagNames(flags uint8) string {
	return formatFlagNames(flags, "imu_cap")
}

func formatFlagNames(flags uint8, imuName string) string {
	var names []string
	for bit, name := range []string{"armed", "ps2", "avoid", "obstacle", imuName, "line", "link", "failsafe"} {
		if flags&(1<<uint(bit)) != 0 {
			names = append(names, name)
		}
	}
	if len(names) == 0 {
		return "-"
	}
	return strings.Join(names, ",")
}

func formatReply(f protocol.Frame) string {
	if f.Len == 0 {
		return "result: (empty response)"
	}
	code := f.Payload[0]
	return "result: " + resultName(code) + " (" + textfmt.Itoa(int(code)) + ")  payload: " + hexPayload(f.Payload[:f.Len])
}

func hexPayload(p []byte) string {
	const digits = "0123456789ABCDEF"
	var b strings.Builder
	for i, v := range p {
		if i > 0 {
			b.WriteByte(' ')
		}
		b.WriteByte(digits[v>>4])
		b.WriteByte(digits[v&0xF])
	}
	if b.Len() == 0 {
		return "(none)"
	}
	return b.String()
}

func exact(args []string, n int, form string) error {
	if len(args) != n {
		return fmt.Errorf("usage: %s", form)
	}
	return nil
}

func parseInt(s string, lo, hi int64) (int64, error) {
	v, err := strconv.ParseInt(s, 10, 32)
	if err != nil {
		return 0, fmt.Errorf("%q is not an integer", s)
	}
	if v < lo || v > hi {
		return 0, fmt.Errorf("%d out of range %d..%d", v, lo, hi)
	}
	return v, nil
}
