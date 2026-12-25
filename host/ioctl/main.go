// Command ioctl 是轻量 Protocol v2 命令行调试工具（支持 serial:// 与 udp://）。
// 直接复用 pkg/protocol 生成的 Result / Mode / Caps String() 方法，零重复枚举表。
// 退出码：0=OK；1=固件拒绝；2=参数错误；3=打开/通信失败。
package main

import (
	"errors"
	"flag"
	"fmt"
	"math"
	"os"
	"strconv"
	"strings"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/transport"
)

const USAGE = `commands (Protocol v2):
  stop
  ping
  status
  telemetry <0|1>
  mode rc|auto-line|auto-avoid|offboard
  arm <0|1>
  drive <throttle> <turn>              -100..100
  wheel <left> <right>                 -100..100
  turn <delta_deg> [speed] [timeoutMs] CCW left > 0, CW right < 0 (100Hz STM32 closed-loop)
  dist <pulses> [speed] [hold:0|1] [timeoutMs]
  pid <kp> <ki> <kd>                   line PID (*1000)
  speedpid <kp> <ki> <kd>              speed PID (*1000)
  headingpid <kp> <ki> <deadband>      heading hold PID (alias: headingpi)
  closedloop <0|1>
  maxpulses <left> <right>
  steer ak|ar
  level <0-90>
  servo <ch> <angle>                   ch 0=steer, 1=sonar; angle 0..180
  servo-pulse <ch> <us>                ch 0=steer, 1=sonar; 500..2500 us
  center                               center steer + gimbal
  gimbal <pitch> <yaw>                 0..180
  reset-yaw`

func main() {
	os.Exit(run(os.Args[1:]))
}

func run(argv []string) int {
	fs := flag.NewFlagSet("ioctl", flag.ContinueOnError)
	fs.SetOutput(os.Stderr)
	port := fs.String("port", "/dev/rfcomm0", "endpoint (serial:///dev/ttyUSB0, /dev/rfcomm0, or udp://host:port)")
	baud := fs.Int("baud", 115200, "serial baud rate")
	timeout := fs.Duration("timeout", 1500*time.Millisecond, "response timeout")
	fs.Usage = func() {
		fmt.Fprintln(os.Stderr, "usage: ioctl [-port serial:///dev/ttyUSB0|udp://host:port] [-baud 115200] <command> [args]")
		fmt.Fprintln(os.Stderr, USAGE)
	}
	if err := fs.Parse(argv); err != nil || fs.NArg() == 0 {
		if fs.NArg() == 0 {
			fs.Usage()
		}
		return 2
	}

	frame, err := parseCommand(fs.Args(), 1)
	if err != nil {
		fmt.Fprintln(os.Stderr, "ioctl:", err)
		fmt.Fprintln(os.Stderr, USAGE)
		return 2
	}

	conn, err := transport.Open(*port, *baud, *timeout)
	if err != nil {
		fmt.Fprintf(os.Stderr, "ioctl: open %s: %v\n", *port, err)
		return 3
	}
	defer conn.Close()

	resp, err := conn.Request(frame)
	if err != nil {
		if errors.Is(err, transport.ErrTimeout) {
			fmt.Fprintf(os.Stderr, "ioctl: %v after %s\n", err, *timeout)
		} else {
			fmt.Fprintf(os.Stderr, "ioctl: %v\n", err)
		}
		return 3
	}

	fmt.Println(formatReply(resp))
	if resp.Dev == protocol.DEV_SYSTEM && resp.Cmd == protocol.CMD_SYSTEM_STATUS {
		if st, ok := protocol.DecodeStatus(resp); ok {
			fmt.Println(formatStatusLine(st))
		}
	}
	if resp.Len == 0 || protocol.Result(resp.Payload[0]) != protocol.RESULT_OK {
		return 1
	}
	return 0
}

func parseCommand(words []string, seq uint8) (protocol.Frame, error) {
	if len(words) == 0 {
		return protocol.Frame{}, errors.New("missing command")
	}
	name, args := strings.ToLower(words[0]), words[1:]
	switch name {
	case "stop":
		return noArg(args, name, protocol.StopFrame(seq))
	case "ping":
		return noArg(args, name, protocol.PingFrame(seq))
	case "status":
		return noArg(args, name, protocol.StatusFrame(seq))
	case "center":
		return noArg(args, name, protocol.SteeringCenterFrame(seq))
	case "reset-yaw":
		return noArg(args, name, protocol.ResetYawFrame(seq))
	case "telemetry":
		on, err := parseBool01(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.TelemetryEnableFrame(seq, on), nil
	case "mode":
		if err := exact(args, 1, "mode rc|auto-line|auto-avoid|offboard"); err != nil {
			return protocol.Frame{}, err
		}
		switch strings.ToLower(args[0]) {
		case "rc", "manual":
			return protocol.ModeFrame(seq, protocol.MODE_RC), nil
		case "auto-line", "line":
			return protocol.ModeFrame(seq, protocol.MODE_AUTO_LINE), nil
		case "auto-avoid", "avoid", "auto":
			return protocol.ModeFrame(seq, protocol.MODE_AUTO_AVOID), nil
		case "offboard", "link":
			return protocol.ModeFrame(seq, protocol.MODE_OFFBOARD), nil
		default:
			return protocol.Frame{}, fmt.Errorf("unknown mode %q", args[0])
		}
	case "arm":
		on, err := parseBool01(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ArmFrame(seq, on), nil
	case "drive":
		t, r, err := parsePair(args, "drive <throttle> <turn>", -100, 100, -100, 100)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.DriveFrame(seq, int8(t), int8(r)), nil
	case "wheel":
		l, r, err := parsePair(args, "wheel <left> <right>", -100, 100, -100, 100)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.WheelFrame(seq, int8(l), int8(r)), nil
	case "turn":
		if len(args) < 1 || len(args) > 3 {
			return protocol.Frame{}, errors.New("usage: turn <delta_deg> [speed] [timeoutMs]")
		}
		deg, err := strconv.ParseFloat(args[0], 64)
		if err != nil || math.IsNaN(deg) || math.IsInf(deg, 0) {
			return protocol.Frame{}, fmt.Errorf("invalid delta_deg %q", args[0])
		}
		cdeg := int64(math.Round(deg * 100.0))
		if cdeg < -32768 || cdeg > 32767 {
			return protocol.Frame{}, fmt.Errorf("delta_deg %g out of int16 cdeg range (-327.68..327.67)", deg)
		}
		spd := int64(45)
		if len(args) >= 2 {
			if spd, err = parseInt(args[1], 1, 100); err != nil {
				return protocol.Frame{}, fmt.Errorf("speed: %w", err)
			}
		}
		toMs := int64(4000)
		if len(args) == 3 {
			if toMs, err = parseInt(args[2], 1, 65535); err != nil {
				return protocol.Frame{}, fmt.Errorf("timeoutMs: %w", err)
			}
		}
		return protocol.TurnAngleFrame(seq, int16(cdeg), uint8(spd), uint16(toMs)), nil
	case "dist":
		if len(args) < 1 || len(args) > 4 {
			return protocol.Frame{}, errors.New("usage: dist <pulses> [speed] [hold:0|1] [timeoutMs]")
		}
		pulses, err := parseInt(args[0], -2147483648, 2147483647)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("pulses: %w", err)
		}
		spd := int64(35)
		if len(args) >= 2 {
			if spd, err = parseInt(args[1], 1, 100); err != nil {
				return protocol.Frame{}, fmt.Errorf("speed: %w", err)
			}
		}
		hold := true
		if len(args) >= 3 {
			switch args[2] {
			case "0":
				hold = false
			case "1":
				hold = true
			default:
				return protocol.Frame{}, fmt.Errorf("hold expects 0 or 1, got %q", args[2])
			}
		}
		toMs := int64(6000)
		if len(args) == 4 {
			if toMs, err = parseInt(args[3], 1, 65535); err != nil {
				return protocol.Frame{}, fmt.Errorf("timeoutMs: %w", err)
			}
		}
		return protocol.DriveDistFrame(seq, int32(pulses), uint8(spd), hold, uint16(toMs)), nil
	case "pid":
		g, err := parsePID3(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.LinePIDFrame(seq, g[0], g[1], g[2]), nil
	case "speedpid":
		g, err := parsePID3(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.SpeedPIDFrame(seq, g[0], g[1], g[2]), nil
	case "headingpid", "headingpi":
		g, err := parsePID3(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.HeadingPIDFrame(seq, g[0], g[1], g[2]), nil
	case "closedloop":
		on, err := parseBool01(name, args)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ClosedLoopFrame(seq, on), nil
	case "maxpulses":
		l, r, err := parsePair(args, "maxpulses <left> <right>", 1, 65535, 1, 65535)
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
		if err := exact(args, 1, "level <0-90>"); err != nil {
			return protocol.Frame{}, err
		}
		lv, err := parseInt(args[0], 0, 90)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("level: %w", err)
		}
		return protocol.LevelFrame(seq, uint8(lv)), nil
	case "servo":
		ch, ang, err := parsePair(args, "servo <ch> <angle>", 0, 1, 0, 180)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ServoAngleFrame(seq, uint8(ch), uint8(ang))
	case "servo-pulse":
		ch, us, err := parsePair(args, "servo-pulse <ch> <us>", 0, 1, 500, 2500)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.ServoPulseFrame(seq, uint8(ch), uint16(us))
	case "gimbal":
		p, y, err := parsePair(args, "gimbal <pitch> <yaw>", 0, 180, 0, 180)
		if err != nil {
			return protocol.Frame{}, err
		}
		return protocol.GimbalFrame(seq, int(p), int(y)), nil
	default:
		return protocol.Frame{}, fmt.Errorf("unknown command %q", name)
	}
}

func noArg(args []string, name string, fr protocol.Frame) (protocol.Frame, error) {
	if err := exact(args, 0, name); err != nil {
		return protocol.Frame{}, err
	}
	return fr, nil
}

func exact(args []string, n int, form string) error {
	if len(args) != n {
		return fmt.Errorf("usage: %s", form)
	}
	return nil
}

func parseInt(s string, lo, hi int64) (int64, error) {
	v, err := strconv.ParseInt(s, 10, 64)
	if err != nil {
		return 0, fmt.Errorf("%q is not an integer", s)
	}
	if v < lo || v > hi {
		return 0, fmt.Errorf("%d out of range %d..%d", v, lo, hi)
	}
	return v, nil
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

func parsePair(args []string, form string, lo0, hi0, lo1, hi1 int64) (int64, int64, error) {
	if err := exact(args, 2, form); err != nil {
		return 0, 0, err
	}
	a, err := parseInt(args[0], lo0, hi0)
	if err != nil {
		return 0, 0, err
	}
	b, err := parseInt(args[1], lo1, hi1)
	if err != nil {
		return 0, 0, err
	}
	return a, b, nil
}

func parsePID3(name string, args []string) ([3]int16, error) {
	var g [3]int16
	if err := exact(args, 3, name+" <kp> <ki> <kd>"); err != nil {
		return g, err
	}
	for i := 0; i < 3; i++ {
		v, err := parseInt(args[i], -32768, 32767)
		if err != nil {
			return g, err
		}
		g[i] = int16(v)
	}
	return g, nil
}

func formatReply(f protocol.Frame) string {
	if f.Len == 0 {
		return "result: (empty response)"
	}
	res := protocol.Result(f.Payload[0])
	return fmt.Sprintf("result: %s (%d)  payload: % X", res.String(), f.Payload[0], f.Payload[:f.Len])
}

func formatStatusLine(st protocol.Status) string {
	return fmt.Sprintf(
		"mode=%s armed=%d level=%d flags=0x%02X caps=0x%04X(%s)",
		st.Mode.String(), st.Armed, st.Level, st.Flags, uint16(st.Caps), st.Caps.String(),
	)
}
