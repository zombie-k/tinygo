// Package link 是 host 工具（ioctl / pi4b / gamepad）共用的串口传输与命令构造层。
//
// 帧格式与固件 pkg/protocol 完全一致：AA 55 同步头，CRC-8（多项式 0x07、
// 初值 0）覆盖 VER..PAYLOAD，0xED 帧尾，整帧最多 42 字节；串口 8N1，默认
// 115200。请求/响应按 TYPE_RSP + Dev + Cmd + Seq 四项匹配，遥测/障碍等事件
// 帧不参与匹配。本包只处理字节与帧，不含控制语义。
// 边界：命令是否生效由固件权限裁决——非 Link 只读+Stop；调参仅在 disarmed
// 或 Link；驱动仅 Link+armed（500ms 无新驱动则超时停车）。
package link

import (
	"errors"
	"fmt"
	"io"
	"path/filepath"
	"strconv"
	"strings"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/textfmt"
	"go.bug.st/serial"
)

// 线上模式字节，镜像 firmware/control.Mode。host 无法 import 固件
// 内部包，因此数值在此重复声明，改动时必须与固件保持同步。
const (
	// MODE_MANUAL 是手动模式（PS2/手柄直接驱动）。
	MODE_MANUAL uint8 = 0
	// MODE_LINE 是循迹模式。
	MODE_LINE uint8 = 1
	// MODE_AUTO 是自动避障模式。
	MODE_AUTO uint8 = 2
	// MODE_LINK 是上位机 Link 模式：仅此模式下 SetReady(true) 可武装，
	// 也只有 Link+armed 时驱动命令才被受理。
	MODE_LINK uint8 = 3
)

// ErrTimeout 表示小车在截止时间前没有回出与请求匹配的响应帧。
var ErrTimeout = errors.New("no response from car (timeout)")

// ErrLinkDown 表示串口节点能打开，但蓝牙 SPP 在限定时间内没有送来任何字节。
// /dev/rfcommN 的 open 会立刻返回，真正的连接还要几秒；这段时间里发的命令
// 被内核先攒着，500ms 的协议超时等不到应答。
var ErrLinkDown = errors.New("bluetooth link is down")

// RFCOMM_CONNECT 是等待 /dev/rfcommN 出现第一批字节的上限。实测这条 HC-05
// 链路从 open 到第一帧大约 5 秒。
const RFCOMM_CONNECT = 8 * time.Second

// READ_SLICE 是单次串口 Read 的阻塞上限；Request/Poll 每轮读后都会重新检查
// 截止时间，短片读让超时判断与 Ctrl-C 都能及时响应。
const READ_SLICE = 20 * time.Millisecond

// MAX_PENDING 是待取帧队列上限。一次串口读取可能解出多帧（遥测、其他请求
// 的响应），读侧只消费其中一帧时其余帧暂存于此；队列满时丢弃最旧的帧，
// 保证长时间只读遥测也不会让内存无限增长。
const MAX_PENDING = 32

// Conn 是一条到小车的串口连接：持有增量解码器、一个 8 位请求序号和待取
// 帧队列。读侧（Request 或 Poll）应由单个 goroutine 使用；Send 可与读并行。
type Conn struct {
	port    serial.Port
	dec     protocol.Decoder
	seq     uint8
	timeout time.Duration
	buf     [64]byte
	pending []protocol.Frame
}

// Open 打开串口并把单次读超时设为 READ_SLICE；timeout 只约束 Request 等待
// 匹配响应的总时长。设置读超时失败时会关闭刚打开的端口再返回错误。
// 对 /dev/rfcommN，open 返回时蓝牙往往还没连上，这里先等到第一批字节再把
// 连接交给调用方；已经到达的帧留在待取队列里。
func Open(name string, baud int, timeout time.Duration) (*Conn, error) {
	p, err := serial.Open(name, &serial.Mode{BaudRate: baud})
	if err != nil {
		return nil, err
	}
	if err := p.SetReadTimeout(READ_SLICE); err != nil {
		p.Close()
		return nil, err
	}
	c := &Conn{port: p, timeout: timeout}
	if isRFComm(name) {
		if err := c.waitConnected(time.Now().Add(RFCOMM_CONNECT)); err != nil {
			c.Close()
			return nil, fmt.Errorf("%w: %s", ErrLinkDown, name)
		}
	}
	return c, nil
}

// isRFComm 只认设备名以 rfcomm 开头的节点。USB 串口打开后就是通的，不能套这几秒等待。
func isRFComm(name string) bool {
	return strings.HasPrefix(filepath.Base(name), "rfcomm")
}

// waitConnected 读到任意字节即认为蓝牙已经连上，并把其中解出的帧入队；
// 每 500ms 主动发一次 Ping 探针，确保固件关闭遥测（TelemetryEnabled=false）时也能建链。
// 截止时间前一直是空读则返回 ErrTimeout，由 Open 换成 ErrLinkDown。
func (c *Conn) waitConnected(deadline time.Time) error {
	var lastProbe time.Time
	for {
		if lastProbe.IsZero() || time.Since(lastProbe) >= 500*time.Millisecond {
			_ = c.Send(PingFrame(c.NextSeq()))
			lastProbe = time.Now()
		}
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			return err
		}
		if n > 0 {
			for i := 0; i < n; i++ {
				if fr, ok := c.dec.Feed(c.buf[i]); ok {
					c.queueFrame(fr)
				}
			}
			return nil
		}
		if !time.Now().Before(deadline) {
			return ErrTimeout
		}
	}
}

// Close 关闭串口。
func (c *Conn) Close() error { return c.port.Close() }

// NextSeq 返回下一个 8 位请求序号：从 1 开始，255 后回绕到 0 继续。
func (c *Conn) NextSeq() uint8 {
	c.seq++
	return c.seq
}

// Send 写出一个已构造好的帧，属 fire-and-forget：不等待响应。编码失败
// （载荷超过 32 字节）或写入不足会返回错误。
func (c *Conn) Send(f protocol.Frame) error {
	var buf [protocol.MAX_FRAME]byte
	n := protocol.Encode(f, buf[:])
	if n == 0 {
		return errors.New("frame encode failed (payload too large)")
	}
	// 串口写可能短写，循环直到整帧发送完毕。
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

// Request 发送 f，并等待 Dev、Cmd、Seq 全部回显匹配的 TYPE_RSP 帧。
// 发送前先清掉待取队列中同 (Dev,Cmd,Seq) 的陈旧残留应答，确保本次一定真实发送 f；
// 每次 Read 解出的全部字节都会完整喂给 Decoder，匹配帧保存并在整块处理完后返回，
// 其余同块粘包帧（遥测/后续响应）全部入队，不会因提前 return 丢失尾部字节。
func (c *Conn) Request(f protocol.Frame) (protocol.Frame, error) {
	// 丢弃此前超时遗留的同标识旧响应，防止不发新帧直接返回陈旧 RSP。
	for {
		if _, ok := c.takeMatching(f); !ok {
			break
		}
	}
	if err := c.Send(f); err != nil {
		return protocol.Frame{}, err
	}
	deadline := time.Now().Add(c.timeout)
	for {
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			return protocol.Frame{}, err
		}
		var matched protocol.Frame
		found := false
		for i := 0; i < n; i++ {
			fr, ok := c.dec.Feed(c.buf[i])
			if !ok {
				continue
			}
			if !found && fr.Type == protocol.TYPE_RSP && fr.Dev == f.Dev && fr.Cmd == f.Cmd && fr.Seq == f.Seq {
				matched = fr
				found = true
				continue
			}
			c.queueFrame(fr)
		}
		if found {
			return matched, nil
		}
		if !time.Now().Before(deadline) {
			return protocol.Frame{}, ErrTimeout
		}
	}
}

// Poll 在 wait 窗口内等待任意一帧；待取队列非空时立即返回队首帧，不读串口。
// 否则读一次串口，把解出的全部帧入队并返回第一帧，其余帧留给后续调用。
// 窗口到期仍无帧时返回 ok=false。pi4b 用它打印顺带到达的遥测，gamepad 用
// 它排空响应、避免串口缓冲堆积。
func (c *Conn) Poll(wait time.Duration) (protocol.Frame, bool, error) {
	if fr, ok := c.takePending(); ok {
		return fr, true, nil
	}
	deadline := time.Now().Add(wait)
	for {
		n, err := c.port.Read(c.buf[:])
		if err != nil {
			return protocol.Frame{}, false, err
		}
		for i := 0; i < n; i++ {
			if fr, ok := c.dec.Feed(c.buf[i]); ok {
				c.queueFrame(fr)
			}
		}
		if fr, ok := c.takePending(); ok {
			return fr, true, nil
		}
		if !time.Now().Before(deadline) {
			return protocol.Frame{}, false, nil
		}
	}
}

// queueFrame 把解码出的帧追加到待取队列尾部；队列已满时丢弃最旧一帧
// （drop-oldest），保持内存有界。读侧单 goroutine 使用，无需加锁。
func (c *Conn) queueFrame(f protocol.Frame) {
	if len(c.pending) >= MAX_PENDING {
		copy(c.pending, c.pending[1:])
		c.pending = c.pending[:MAX_PENDING-1]
	}
	c.pending = append(c.pending, f)
}

// DiscardPending 丢掉已经入队、还没被 Poll/Request 取走的帧。
// 蓝牙等待和启动三帧期间攒下的遥测是武装前的状态，不能再拿来判断链路。
func (c *Conn) DiscardPending() {
	c.pending = nil
}

// takePending 按先进先出弹出队首帧；队列为空时 ok=false。
func (c *Conn) takePending() (protocol.Frame, bool) {
	if len(c.pending) == 0 {
		return protocol.Frame{}, false
	}
	f := c.pending[0]
	copy(c.pending, c.pending[1:])
	c.pending = c.pending[:len(c.pending)-1]
	return f, true
}

// takeMatching 在待取队列中查找 TYPE_RSP + Dev + Cmd + Seq 四项全部匹配的
// 响应并移除；未匹配的帧保持原有相对顺序留在队列中。
func (c *Conn) takeMatching(req protocol.Frame) (protocol.Frame, bool) {
	for i, f := range c.pending {
		if f.Type == protocol.TYPE_RSP && f.Dev == req.Dev && f.Cmd == req.Cmd && f.Seq == req.Seq {
			copy(c.pending[i:], c.pending[i+1:])
			c.pending = c.pending[:len(c.pending)-1]
			return f, true
		}
	}
	return protocol.Frame{}, false
}

// 以下帧构造函数；载荷布局全部镜像固件 firmware/comm 的约定。

// StopFrame 构造 System.Stop：永远受理的急停，固件停车并 disarm。
func StopFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, seq, nil)
}

// PingFrame 构造 System.Ping（只读探活）。
func PingFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, seq, nil)
}

// StatusFrame 构造 System.Status（只读查询）；成功响应载荷为
// [result,mode,armed,level,flags]。
func StatusFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STATUS, seq, nil)
}

// ModeFrame 构造 System.SetMode，mode 取 MODE_MANUAL..MODE_LINK。
func ModeFrame(seq, mode uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, seq, []byte{mode})
}

// ArmFrame 构造 System.SetReady：armed=true 仅在 Link 模式内受理（武装并
// 清除故障锁存）；armed=false 在任何状态都受理（有序解除武装）。
func ArmFrame(seq uint8, armed bool) protocol.Frame {
	var p byte
	if armed {
		p = 1
	}
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, seq, []byte{p})
}

// DriveFrame 构造 Chassis.SetDrive：throttle/turn 为 int8 百分比（-100..100）。
// 仅 Link 且已武装时受理；固件会锁存最后一条驱动并以 500ms 超时兜底。
func DriveFrame(seq uint8, throttle, turn int8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, seq, []byte{byte(throttle), byte(turn)})
}

// WheelFrame 构造 Chassis.SetWheel：left/right 为 int8 百分比（-100..100）。
// 与 SetDrive 一样仅 Link+armed 受理。
func WheelFrame(seq uint8, left, right int8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_WHEEL, seq, []byte{byte(left), byte(right)})
}

// PIDFrame 构造 Chassis.SetPID：Kp/Ki/Kd 为三个大端 int16，调用方须先把
// 浮点增益 ×1000（例如 Kp=1.5 → 1500）。仅未武装或 Link 时允许调参。
func PIDFrame(seq uint8, kp, ki, kd int16) protocol.Frame {
	p := make([]byte, 6)
	putBE16(p[0:], kp)
	putBE16(p[2:], ki)
	putBE16(p[4:], kd)
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, seq, p)
}

// LevelFrame 构造 Chassis.SetLevel（速度档 0..255，固件再按 MaxLevel 夹紧）。
func LevelFrame(seq, level uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_LEVEL, seq, []byte{level})
}

// SpeedPIDFrame 构造 Chassis.SetSpeedPID：编码器闭环速度环的 Kp/Ki/Kd，
// 三个大端 int16，调用方须先把浮点增益 ×1000。权限与 SetPID 相同
// （未武装或 Link）。
func SpeedPIDFrame(seq uint8, kp, ki, kd int16) protocol.Frame {
	p := make([]byte, 6)
	putBE16(p[0:], kp)
	putBE16(p[2:], ki)
	putBE16(p[4:], kd)
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_SPEED_PID, seq, p)
}

// ClosedLoopFrame 构造 Chassis.SetClosedLoop：1=启用编码器速度环，
// 0=关闭并退回目标直通 PWM。仅 PERM_TUNE（未武装或 Link）受理。
func ClosedLoopFrame(seq uint8, enabled bool) protocol.Frame {
	var p byte
	if enabled {
		p = 1
	}
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, seq, []byte{p})
}

// MaxPulsesFrame 构造 Chassis.SetMaxPulses：左右轮满速 50ms 编码器脉冲数，
// 各为大端 u16，必须 >0。仅 PERM_TUNE 受理。
func MaxPulsesFrame(seq uint8, left, right uint16) protocol.Frame {
	p := make([]byte, 4)
	putBE16(p[0:], int16(left))
	putBE16(p[2:], int16(right))
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_MAX_PULSES, seq, p)
}

// ServoAngleFrame 构造舵机角度请求：ch0 = Steering.SetAngle（转向舵机），
// ch1 = Sonar.SetServoAngle（声呐扫描舵机）；角度 0..180。越界角度或未知
// 通道在本地直接报错，不会占用串口。调参权限：未武装或 Link。
func ServoAngleFrame(seq, ch, angle uint8) (protocol.Frame, error) {
	if angle > 180 {
		return protocol.Frame{}, fmt.Errorf("angle %d out of range 0..180", angle)
	}
	switch ch {
	case 0:
		return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, seq, []byte{angle}), nil
	case 1:
		return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SONAR, protocol.CMD_SONAR_SET_SERVO, seq, []byte{angle}), nil
	default:
		return protocol.Frame{}, fmt.Errorf("servo channel %d unsupported (0=steering, 1=sonar)", ch)
	}
}

// GimbalAngleFrame 构造二维云台双轴原子角度请求帧（DEV_STEERING / CMD_STEERING_GIMBAL）：
// PAYLOAD[0]=pitch (0..180°), PAYLOAD[1]=yaw (0..180°)。
func GimbalAngleFrame(seq, pitch, yaw uint8) (protocol.Frame, error) {
	if pitch > 180 || yaw > 180 {
		return protocol.Frame{}, fmt.Errorf("gimbal angle out of range 0..180 (pitch=%d yaw=%d)", pitch, yaw)
	}
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, seq, []byte{pitch, yaw}), nil
}

// ServoPulseFrame 构造 Steering.SetPulse：载荷为 u16 大端，线上单位是微秒
// （µs），固件内部再 ×1000 换算成 ns。本协议只有转向舵机（ch0）有脉宽命令。
func ServoPulseFrame(seq, ch uint8, us uint16) (protocol.Frame, error) {
	if ch != 0 {
		return protocol.Frame{}, fmt.Errorf("servo-pulse channel %d unsupported (only 0=steering)", ch)
	}
	p := make([]byte, 2)
	putBE16(p, int16(us))
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, seq, p), nil
}

// SonarFrame 构造 Sonar.Read（只读测距）。
func SonarFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SONAR, protocol.CMD_SONAR_READ, seq, nil)
}

// ParseCommand 把 CLI 单词序列转成请求帧，ioctl 与 pi4b 交互台共用；seq 由
// 调用方分配（ioctl 固定为 1，pi4b 用 Conn.NextSeq）。
//
// 子命令（参数先经 exact/parseInt 校验，越界输入在开串口/发帧前即报错）：
//
//	stop                    System.Stop：永远受理，停车并 disarm
//	ping / status           System.Ping / Status：只读
//	drive <t> <turn>        Chassis.SetDrive，int8×2，-100..100；仅 Link+armed
//	wheel <l> <r>           Chassis.SetWheel，int8×2，-100..100；仅 Link+armed
//	mode manual|line|auto|link   System.SetMode
//	arm 0|1                 System.SetReady；arm=1 仅 Link 内有效
//	pid <kp> <ki> <kd>      Chassis.SetPID，int16×3 大端，增益×1000（循迹）
//	speedpid <kp> <ki> <kd> Chassis.SetSpeedPID，编码器速度环，增益×1000
//	closedloop <0|1>        Chassis.SetClosedLoop，1=闭环 / 0=开环
//	maxpulses <l> <r>       Chassis.SetMaxPulses，左右满速 50ms 脉冲数（>0）
//	level <0-255>           Chassis.SetLevel
//	servo <ch> <angle>      ch0=Steering 角度，ch1=Sonar 角度，0..180
//	servo-pulse <ch> <us>   ch0=Steering.SetPulse，线上 u16 微秒（µs）
//	sonar                   Sonar.Read
//
// 本函数只做格式与范围校验；权限与状态（BUSY/NOT_ARMED/UNSUPPORTED）由固件
// 裁决，并通过响应首字节结果码回传。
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
		if err := exact(args, 1, "mode manual|line|auto|link"); err != nil {
			return protocol.Frame{}, err
		}
		var mode uint8
		switch args[0] {
		case "manual":
			mode = MODE_MANUAL
		case "line":
			mode = MODE_LINE
		case "auto":
			mode = MODE_AUTO
		case "link":
			mode = MODE_LINK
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
		return SpeedPIDFrame(seq, g[0], g[1], g[2]), nil
	case "closedloop":
		if err := exact(args, 1, "closedloop 0|1"); err != nil {
			return protocol.Frame{}, err
		}
		switch args[0] {
		case "0":
			return ClosedLoopFrame(seq, false), nil
		case "1":
			return ClosedLoopFrame(seq, true), nil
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
		return MaxPulsesFrame(seq, uint16(l), uint16(r)), nil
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

// USAGE 是 ioctl 与 pi4b 共用的命令清单文本；注意 arm 1 必须先 mode link。
const USAGE = `commands:
  stop
  ping
  status
  drive <throttle> <turn>      throttle/turn -100..100
  wheel <left> <right>         wheel speeds -100..100
  mode manual|line|auto|link
  arm 0|1                      arm only works after entering Link
  pid <kp> <ki> <kd>           line PID, gains scaled by 1000 (int16)
  speedpid <kp> <ki> <kd>      encoder speed-loop PID, gains scaled by 1000
  closedloop <0|1>             1=closed-loop speed control, 0=open-loop
  maxpulses <l> <r>            full-speed encoder pulses per 50ms (>0)
  level <0-255>
  servo <ch> <angle>           ch 0=steering, 1=sonar; angle 0..180
  servo-pulse <ch> <us>        ch 0=steering; pulse width in MICROSECONDS
  sonar`

// ResultName 把响应首字节的结果码翻译成固件定义的名称。
func ResultName(code uint8) string {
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

// ModeName 把模式字节翻译成 CLI 使用的名称。
func ModeName(mode uint8) string {
	switch mode {
	case MODE_MANUAL:
		return "manual"
	case MODE_LINE:
		return "line"
	case MODE_AUTO:
		return "auto"
	case MODE_LINK:
		return "link"
	default:
		return "mode(" + textfmt.Itoa(int(mode)) + ")"
	}
}

// Status 是 System.Status 成功响应的解码结果，对应载荷
// [result, mode, armed, level, flags]；其中 result 已校验为 RESULT_OK。
// Mode 取 MODE_MANUAL..MODE_LINK；Armed 0/1；Level 为速度档；Flags 位定义见
// StatusFlagNames（Status 的 bit4 是车型能力 HasIMU，不是 IMU 健康）。
type Status struct {
	Mode, Armed, Level, Flags uint8
}

// DecodeStatus 解析 System.Status 响应；载荷不足 5 字节或首字节不是
// RESULT_OK 时返回 false。
func DecodeStatus(f protocol.Frame) (Status, bool) {
	if f.Len < 5 || f.Payload[0] != protocol.RESULT_OK {
		return Status{}, false
	}
	return Status{
		Mode:  f.Payload[1],
		Armed: f.Payload[2],
		Level: f.Payload[3],
		Flags: f.Payload[4],
	}, true
}

// FlagNames 渲染遥测 flags（及与遥测同义的位）：bit0 armed、bit1 ps2、
// bit2 避障中、bit3 有障碍、bit4 imu（IMU 可信/健康）、bit5 循迹见线、
// bit6 link、bit7 failsafe；无置位返回 "-"。
func FlagNames(flags uint8) string {
	return flagNames(flags, "imu")
}

// StatusFlagNames 渲染 System.Status 的 flags：位布局与遥测相同，但 bit4
// 是车型能力 HasIMU，而不是当前 IMU 是否健康；因此输出 imu_cap，避免与
// 遥测的 imu 混淆。其余位名与 FlagNames 一致。
func StatusFlagNames(flags uint8) string {
	return flagNames(flags, "imu_cap")
}

// flagNames 按位拼接名称；bit4 的显示名由调用方选择（telemetry=imu，
// status=imu_cap）。
func flagNames(flags uint8, imuName string) string {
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

// FormatReply 把响应渲染成 "result: <名称> (<码>) payload: <HEX>" 一行；
// 空载荷响应单独提示。
func FormatReply(f protocol.Frame) string {
	if f.Len == 0 {
		return "result: (empty response)"
	}
	code := f.Payload[0]
	return "result: " + ResultName(code) + " (" + textfmt.Itoa(int(code)) + ")  payload: " + hexPayload(f.Payload[:f.Len])
}

// hexPayload 把字节串渲染成空格分隔的大写十六进制；空输入返回 "(none)"。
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

// putBE16 按大端写入有符号 16 位值；先转 uint16 保留补码位模式，因此
// 超过 32767 的 u16 脉宽（如 65535µs）字节表示依然正确。
func putBE16(dst []byte, v int16) {
	u := uint16(v)
	dst[0] = byte(u >> 8)
	dst[1] = byte(u)
}

// exact 校验参数个数；不匹配时用 form 生成 usage 错误文本。
func exact(args []string, n int, form string) error {
	if len(args) != n {
		return fmt.Errorf("usage: %s", form)
	}
	return nil
}

// parseInt 解析十进制整数并做闭区间校验，供各子命令在发帧前拦截越界输入。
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
