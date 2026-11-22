// Package link is the shared serial transport and command builders for the
// host tools (host/ioctl, host/pi4b, host/gamepad).
//
// It speaks the same frame format as the firmware (pkg/protocol): 0xAA 0x55
// header, CRC-8 over VER..payload, 0xED tail, at most 42 bytes per frame.
package link

import (
	"errors"
	"fmt"
	"io"
	"strconv"
	"strings"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/textfmt"
	"go.bug.st/serial"
)

// Control modes on the wire. These mirror firmware/internal/control.Mode;
// host tools cannot import firmware internals, so the values are repeated
// here and must stay in sync.
const (
	ModeManual  uint8 = 0
	ModeTracker uint8 = 1
	ModeAuto    uint8 = 2
	ModeLink    uint8 = 3
)

// ErrTimeout is returned when the car does not answer before the deadline.
var ErrTimeout = errors.New("no response from car (timeout)")

// readSlice is how long one port read blocks before Request/Poll re-check
// their deadline. It keeps Ctrl-C and deadline handling responsive.
const readSlice = 20 * time.Millisecond

// Conn is a serial connection to one car.
type Conn struct {
	port    serial.Port
	dec     protocol.Decoder
	seq     uint8
	timeout time.Duration
	buf     [64]byte
}

// Open opens the serial port. Timeout bounds Request waits.
func Open(name string, baud int, timeout time.Duration) (*Conn, error) {
	p, err := serial.Open(name, &serial.Mode{BaudRate: baud})
	if err != nil {
		return nil, err
	}
	if err := p.SetReadTimeout(readSlice); err != nil {
		p.Close()
		return nil, err
	}
	return &Conn{port: p, timeout: timeout}, nil
}

// Close releases the serial port.
func (c *Conn) Close() error { return c.port.Close() }

// NextSeq returns the next 8-bit sequence number (1, 2, ... wrapping at 0).
func (c *Conn) NextSeq() uint8 {
	c.seq++
	return c.seq
}

// Send writes one already-built frame. It is fire-and-forget: no response is
// awaited. Encode failures (payload too large, ...) are reported.
func (c *Conn) Send(f protocol.Frame) error {
	var buf [protocol.MaxFrame]byte
	n := protocol.Encode(f, buf[:])
	if n == 0 {
		return errors.New("frame encode failed (payload too large)")
	}
	for off := 0; off < n; {
		m, err := c.port.Write(buf[off:n])
		if err != nil {
			return err
		}
		if m == 0 {
			return io.ErrUnexpectedEOF
		}
		off += m
	}
	return nil
}

// Request sends f and waits for the response echoing its Dev, Cmd, and Seq.
// Unsolicited event frames (telemetry, obstacle, ...) and unrelated replies
// are skipped.
func (c *Conn) Request(f protocol.Frame) (protocol.Frame, error) {
	if err := c.Send(f); err != nil {
		return protocol.Frame{}, err
	}
	deadline := time.Now().Add(c.timeout)
	for {
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			return protocol.Frame{}, err
		}
		for i := 0; i < n; i++ {
			fr, ok := c.dec.Feed(c.buf[i])
			if ok && fr.Type == protocol.TypeRsp && fr.Dev == f.Dev && fr.Cmd == f.Cmd && fr.Seq == f.Seq {
				return fr, nil
			}
		}
		if !time.Now().Before(deadline) {
			return protocol.Frame{}, ErrTimeout
		}
	}
}

// Poll waits up to wait for any frame. It returns ok=false when the window
// expires without a frame. Callers use it to print telemetry while idle.
func (c *Conn) Poll(wait time.Duration) (protocol.Frame, bool, error) {
	deadline := time.Now().Add(wait)
	for {
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			return protocol.Frame{}, false, err
		}
		for i := 0; i < n; i++ {
			if fr, ok := c.dec.Feed(c.buf[i]); ok {
				return fr, true, nil
			}
		}
		if !time.Now().Before(deadline) {
			return protocol.Frame{}, false, nil
		}
	}
}

// Frame builders. All payload layouts mirror firmware/internal/comm.

// StopFrame builds System.Stop, the always-accepted emergency stop.
func StopFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStop, seq, nil)
}

// PingFrame builds System.Ping.
func PingFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemPing, seq, nil)
}

// StatusFrame builds System.Status.
func StatusFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStatus, seq, nil)
}

// ModeFrame builds System.SetMode.
func ModeFrame(seq, mode uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetMode, seq, []byte{mode})
}

// ArmFrame builds System.SetReady (1 = arm in Link, 0 = disarm anywhere).
func ArmFrame(seq uint8, armed bool) protocol.Frame {
	var p byte
	if armed {
		p = 1
	}
	return protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, seq, []byte{p})
}

// DriveFrame builds Chassis.SetDrive (throttle, turn in -100..100).
func DriveFrame(seq uint8, throttle, turn int8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, seq, []byte{byte(throttle), byte(turn)})
}

// WheelFrame builds Chassis.SetWheel (left, right in -100..100).
func WheelFrame(seq uint8, left, right int8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisWheel, seq, []byte{byte(left), byte(right)})
}

// PIDFrame builds Chassis.SetPID with gains scaled by 1000.
func PIDFrame(seq uint8, kp, ki, kd int16) protocol.Frame {
	p := make([]byte, 6)
	putBE16(p[0:], kp)
	putBE16(p[2:], ki)
	putBE16(p[4:], kd)
	return protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetPID, seq, p)
}

// LevelFrame builds Chassis.SetLevel.
func LevelFrame(seq, level uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetLevel, seq, []byte{level})
}

// ServoAngleFrame builds a servo angle request. Channel 0 is the steering
// servo (DevSteering.SetAngle); channel 1 is the sonar servo
// (DevSonar.SetServoAngle). Angle must be 0..180.
func ServoAngleFrame(seq, ch, angle uint8) (protocol.Frame, error) {
	if angle > 180 {
		return protocol.Frame{}, fmt.Errorf("angle %d out of range 0..180", angle)
	}
	switch ch {
	case 0:
		return protocol.NewFrame(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringAngle, seq, []byte{angle}), nil
	case 1:
		return protocol.NewFrame(protocol.TypeReq, protocol.DevSonar, protocol.CmdSonarSetServo, seq, []byte{angle}), nil
	default:
		return protocol.Frame{}, fmt.Errorf("servo channel %d unsupported (0=steering, 1=sonar)", ch)
	}
}

// ServoPulseFrame builds Steering.SetPulse. The wire unit is microseconds.
// Only the steering servo (channel 0) has a pulse command in this protocol.
func ServoPulseFrame(seq, ch uint8, us uint16) (protocol.Frame, error) {
	if ch != 0 {
		return protocol.Frame{}, fmt.Errorf("servo-pulse channel %d unsupported (only 0=steering)", ch)
	}
	p := make([]byte, 2)
	putBE16(p, int16(us))
	return protocol.NewFrame(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringPulse, seq, p), nil
}

// SonarFrame builds Sonar.Read.
func SonarFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, protocol.DevSonar, protocol.CmdSonarRead, seq, nil)
}

// ParseCommand turns CLI words into a request frame. It is shared by ioctl
// and the pi4b interactive console. Usage is printed by Usage.
func ParseCommand(words []string, seq uint8) (protocol.Frame, error) {
	if len(words) == 0 {
		return protocol.Frame{}, errors.New("missing command")
	}
	name, args := words[0], words[1:]
	switch name {
	case "stop":
		if err := exact(args, 0, "stop"); err != nil {
			return protocol.Frame{}, err
		}
		return StopFrame(seq), nil
	case "ping":
		if err := exact(args, 0, "ping"); err != nil {
			return protocol.Frame{}, err
		}
		return PingFrame(seq), nil
	case "status":
		if err := exact(args, 0, "status"); err != nil {
			return protocol.Frame{}, err
		}
		return StatusFrame(seq), nil
	case "sonar":
		if err := exact(args, 0, "sonar"); err != nil {
			return protocol.Frame{}, err
		}
		return SonarFrame(seq), nil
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
		return DriveFrame(seq, int8(t), int8(r)), nil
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
		return WheelFrame(seq, int8(l), int8(r)), nil
	case "mode":
		if err := exact(args, 1, "mode manual|tracker|auto|link"); err != nil {
			return protocol.Frame{}, err
		}
		var mode uint8
		switch args[0] {
		case "manual":
			mode = ModeManual
		case "tracker":
			mode = ModeTracker
		case "auto":
			mode = ModeAuto
		case "link":
			mode = ModeLink
		default:
			return protocol.Frame{}, fmt.Errorf("unknown mode %q", args[0])
		}
		return ModeFrame(seq, mode), nil
	case "arm":
		if err := exact(args, 1, "arm 0|1"); err != nil {
			return protocol.Frame{}, err
		}
		switch args[0] {
		case "0":
			return ArmFrame(seq, false), nil
		case "1":
			return ArmFrame(seq, true), nil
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
		return PIDFrame(seq, g[0], g[1], g[2]), nil
	case "level":
		if err := exact(args, 1, "level <n>"); err != nil {
			return protocol.Frame{}, err
		}
		n, err := parseInt(args[0], 0, 255)
		if err != nil {
			return protocol.Frame{}, fmt.Errorf("level: %v", err)
		}
		return LevelFrame(seq, uint8(n)), nil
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
		return ServoAngleFrame(seq, uint8(ch), uint8(angle))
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
		return ServoPulseFrame(seq, uint8(ch), uint16(us))
	default:
		return protocol.Frame{}, fmt.Errorf("unknown command %q", name)
	}
}

// Usage is the shared command list printed by both tools.
const Usage = `commands:
  stop
  ping
  status
  drive <throttle> <turn>      throttle/turn -100..100
  wheel <left> <right>         wheel speeds -100..100
  mode manual|tracker|auto|link
  arm 0|1                      arm only works after entering Link
  pid <kp> <ki> <kd>           gains scaled by 1000 (int16)
  level <0-255>
  servo <ch> <angle>           ch 0=steering, 1=sonar; angle 0..180
  servo-pulse <ch> <us>        ch 0=steering; pulse width in MICROSECONDS
  sonar`

// ResultName names a response result code.
func ResultName(code uint8) string {
	switch code {
	case protocol.ResultOK:
		return "OK"
	case protocol.ResultBadFrame:
		return "BAD_FRAME"
	case protocol.ResultUnknownCmd:
		return "UNKNOWN_CMD"
	case protocol.ResultBadParam:
		return "BAD_PARAM"
	case protocol.ResultBusy:
		return "BUSY"
	case protocol.ResultNotArmed:
		return "NOT_ARMED"
	case protocol.ResultUnsupported:
		return "UNSUPPORTED"
	default:
		return "UNKNOWN(" + textfmt.Itoa(int(code)) + ")"
	}
}

// ModeName names a mode byte.
func ModeName(mode uint8) string {
	switch mode {
	case ModeManual:
		return "manual"
	case ModeTracker:
		return "tracker"
	case ModeAuto:
		return "auto"
	case ModeLink:
		return "link"
	default:
		return "mode(" + textfmt.Itoa(int(mode)) + ")"
	}
}

// Status is the decoded System.Status response payload:
// [result, mode, armed, level, flags].
type Status struct {
	Mode, Armed, Level, Flags uint8
}

// DecodeStatus parses a System.Status reply.
func DecodeStatus(f protocol.Frame) (Status, bool) {
	if f.Len < 5 || f.Payload[0] != protocol.ResultOK {
		return Status{}, false
	}
	return Status{
		Mode:  f.Payload[1],
		Armed: f.Payload[2],
		Level: f.Payload[3],
		Flags: f.Payload[4],
	}, true
}

// FlagNames renders the status/telemetry flag bits.
func FlagNames(flags uint8) string {
	var names []string
	for bit, name := range []string{"armed", "ps2", "avoid", "obstacle", "imu", "line", "link", "failsafe"} {
		if flags&(1<<uint(bit)) != 0 {
			names = append(names, name)
		}
	}
	if len(names) == 0 {
		return "-"
	}
	return strings.Join(names, ",")
}

// FormatReply renders a response's result code and payload for printing.
func FormatReply(f protocol.Frame) string {
	if f.Len == 0 {
		return "result: (empty response)"
	}
	code := f.Payload[0]
	return "result: " + ResultName(code) + " (" + textfmt.Itoa(int(code)) + ")  payload: " + hexPayload(f.Payload[:f.Len])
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

// putBE16 writes a signed 16-bit value big-endian.
func putBE16(dst []byte, v int16) {
	u := uint16(v)
	dst[0] = byte(u >> 8)
	dst[1] = byte(u)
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
