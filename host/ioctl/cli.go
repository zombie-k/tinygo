package main

import (
	"errors"
	"fmt"
	"strconv"
	"strings"

	"github.com/zombie-k/tinygo/pkg/protocol"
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
  headingpi <kp> <ki> <db>     auto heading-hold PI + deadband (0.01 deg)
  closedloop <0|1>             1=closed-loop speed control, 0=open-loop
  maxpulses <l> <r>            full-speed encoder pulses per 50ms (>0)
  steer ak|ar                  switch steering strategy (ackermann|arcade, CAP_STEER_SERVO only)
  level <0-255>
  servo <ch> <angle>           ch 0=steering, 1=sonar; angle 0..180
  servo-pulse <ch> <us>        ch 0=steering, 1=sonar; pulse width in MICROSECONDS
  gimbal <pitch> <yaw>         2D vision gimbal ch3/ch2 angles 0..180
  sonar`

var noArgCommands = map[string]func(uint8) protocol.Frame{
	"stop":   protocol.StopFrame,
	"ping":   protocol.PingFrame,
	"status": protocol.StatusFrame,
	"sonar":  protocol.SonarFrame,
}

// parseCommand 把 CLI 单词序列转成 protocol.Frame 请求帧。
func parseCommand(words []string, seq uint8) (protocol.Frame, error) {
	if len(words) == 0 {
		return protocol.Frame{}, errors.New("missing command")
	}
	name, args := words[0], words[1:]
	if fn, ok := noArgCommands[name]; ok {
		if err := exact(args, 0, name); err != nil {
			return protocol.Frame{}, err
		}
		return fn(seq), nil
	}
	switch name {
	case "drive":
		t, r, err := parsePair(args, "drive <throttle> <turn>", "throttle", "turn", -100, 100, -100, 100)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.DriveFrame(seq, int8(t), int8(r)), nil
	case "wheel":
		l, r, err := parsePair(args, "wheel <left> <right>", "left", "right", -100, 100, -100, 100)
		if err != nil {
			return protocol.Frame{}, err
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
		on, err := parseBool01(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ArmFrame(seq, on), nil
	case "pid":
		g, err := parsePID3(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.PIDFrame(seq, g[0], g[1], g[2]), nil
	case "speedpid":
		g, err := parsePID3(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.SpeedPIDFrame(seq, g[0], g[1], g[2]), nil
	case "headingpi":
		g, err := parsePID3(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.HeadingPIFrame(seq, g[0], g[1], g[2]), nil
	case "closedloop":
		on, err := parseBool01(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ClosedLoopFrame(seq, on), nil
	case "maxpulses":
		l, r, err := parsePair(args, "maxpulses <left> <right>", "left", "right", 1, 65535, 1, 65535)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.MaxPulsesFrame(seq, uint16(l), uint16(r)), nil
	case "steer":
		if err := exact(args, 1, "steer ak|ar"); err != nil {
			return protocol.Frame{}, err
		}
		switch strings.ToLower(args[0]) {
		case "ak", "ackermann", "1":
			return protocol.SteerStrategyFrame(seq, true), nil
		case "ar", "arcade", "diff", "0":
			return protocol.SteerStrategyFrame(seq, false), nil
		default:
			return protocol.Frame{}, fmt.Errorf("unknown steer strategy %q (use ak|ar)", args[0])
		}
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
		ch, angle, err := parsePair(args, "servo <ch> <angle>", "channel", "angle", 0, 255, 0, 180)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ServoAngleFrame(seq, uint8(ch), uint8(angle))
	case "servo-pulse":
		ch, us, err := parsePair(args, "servo-pulse <ch> <us>", "channel", "pulse", 0, 255, 0, 65535)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ServoPulseFrame(seq, uint8(ch), uint16(us))
	case "gimbal":
		pitch, yaw, err := parsePair(args, "gimbal <pitch> <yaw>", "pitch", "yaw", 0, 180, 0, 180)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.GimbalFrame(seq, int(pitch), int(yaw)), nil
	default:
		return protocol.Frame{}, fmt.Errorf("unknown command %q", name)
	}
}

func parseBool01(name string, args []string) (bool, error) {
	if err := exact(args, 1, name+" 0|1"); err != nil {
		return false, err
	}
	switch args[0] {
	case "0":
		return false, nil
	case "1":
		return true, nil
	default:
		return false, fmt.Errorf("%s expects 0 or 1, got %q", name, args[0])
	}
}

func parsePair(args []string, form, l0, l1 string, lo0, hi0, lo1, hi1 int64) (int64, int64, error) {
	if err := exact(args, 2, form); err != nil {
		return 0, 0, err
	}
	a, err := parseInt(args[0], lo0, hi0)
	if err != nil {
		return 0, 0, fmt.Errorf("%s: %v", l0, err)
	}
	b, err := parseInt(args[1], lo1, hi1)
	if err != nil {
		return 0, 0, fmt.Errorf("%s: %v", l1, err)
	}
	return a, b, nil
}

func parsePID3(name string, args []string) ([3]int16, error) {
	var g [3]int16
	if err := exact(args, 3, name+" <kp> <ki> <kd>"); err != nil {
		return g, err
	}
	for i, label := range []string{"kp", "ki", "kd"} {
		v, err := parseInt(args[i], -32768, 32767)
		if err != nil {
			return g, fmt.Errorf("%s: %v", label, err)
		}
		g[i] = int16(v)
	}
	return g, nil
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
		return "UNKNOWN(" + strconv.Itoa(int(code)) + ")"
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
		return "mode(" + strconv.Itoa(int(mode)) + ")"
	}
}

func flagNames(flags uint8) string {
	return formatFlagNames(flags, "imu")
}

func statusFlagNames(flags uint8) string {
	return formatFlagNames(flags, "imu")
}

func capNames(caps protocol.Caps) string {
	specs := []struct {
		bit  protocol.Caps
		name string
	}{
		{protocol.CAP_STEER_SERVO, "steer_servo"},
		{protocol.CAP_GIMBAL, "gimbal"},
		{protocol.CAP_IMU, "imu"},
		{protocol.CAP_ENCODERS, "encoders"},
		{protocol.CAP_LINE, "line"},
		{protocol.CAP_IR, "ir"},
		{protocol.CAP_SONAR_SERVO, "sonar_servo"},
		{protocol.CAP_AUTO_AVOID, "auto_avoid"},
		{protocol.CAP_OFFBOARD, "offboard"},
	}
	var names []string
	for _, s := range specs {
		if caps&s.bit != 0 {
			names = append(names, s.name)
		}
	}
	if len(names) == 0 {
		return "-"
	}
	return strings.Join(names, ",")
}

func formatStatusLine(st protocol.Status) string {
	base := fmt.Sprintf("mode=%s armed=%d level=%d flags=%s",
		modeName(st.Mode), st.Armed, st.Level, statusFlagNames(st.Flags))
	if st.HasCaps {
		return fmt.Sprintf("%s caps=0x%04X(%s)", base, uint16(st.Caps), capNames(st.Caps))
	}
	return base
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
	return "result: " + resultName(code) + " (" + strconv.Itoa(int(code)) + ")  payload: " + hexPayload(f.Payload[:f.Len])
}

func hexPayload(p []byte) string {
	if len(p) == 0 {
		return "(none)"
	}
	return fmt.Sprintf("% X", p)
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
