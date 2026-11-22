package main

import (
	"encoding/binary"
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/tracking"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"tinygo.org/x/drivers/pca9685"
)

var (
	uart = machine.UART1
	led  = machine.LED
	i2c  = machine.I2C1

	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB15
	AIN2 = machine.PB14
	BIN1 = machine.PB13
	BIN2 = machine.PB12

	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	trig = machine.PB10
	echo = machine.PB11

	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2

	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC14
)

type app struct {
	cfg Config

	driver     *motor.L298N
	oled       *display.OLED
	servos     pca9685.Dev
	encL       *encoder.HardwareEncoder
	encR       *encoder.HardwareEncoder
	speed      *car.SpeedController
	tracker    *tracking.Tracker
	ps2        *remote.PlayStation
	trackerPID *pid.Controller
	dwtOK      bool

	mode   car.Mode
	ready  bool
	conn   bool
	level  int16
	stickY int16
	stickX int16

	throttle     int16
	turn         int16
	trkErr       int32
	dist         int32
	lastDistTick int
	speedL       int16
	speedR       int16

	linkThrottle int16
	linkTurn     int16
	lastLink     time.Time

	telemetrySeq uint8
	telemetryDiv int
	uartCmd      chan protocol.Packet
}

func main() {
	time.Sleep(time.Second)
	a := &app{cfg: defaultConfig, dist: -1}
	a.setup()
	go a.uartReceiver()

	if !a.dwtOK {
		a.failSafe("DWT FAIL")
	}
	ticker := dwt.NewTicker(10_000)
	tick := 0
	misses := 0
	for {
		if !ticker.Tick() {
			misses++
			if misses > 1000 {
				a.failSafe("DWT STALL")
			}
			time.Sleep(time.Millisecond)
			continue
		}
		misses = 0
		now := time.Now()
		tick++
		a.handleUART(now)
		if tick%5 == 0 {
			a.pollPS2()
			if d := ultrasonic.GetDistance(); d >= 0 {
				a.dist = d
				a.lastDistTick = tick
			}
			ultrasonic.Trigger()
		}
		if tick-a.lastDistTick > 15 {
			a.dist = -1
		}
		if tick%2 == 0 {
			a.control(now)
		}
		// 50ms 速度环：读编码器、跑增量 PID、写 L298N。
		if tick%5 == 0 {
			a.speedTick()
		}
		if tick%a.telemetryDiv == 0 {
			a.sendTelemetry()
		}
		if tick%25 == 0 {
			a.draw()
		}
	}
}

func (a *app) setup() {
	tool.DisableJTAG()

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	a.dwtOK = dwt.Enable()

	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	a.servos = pca9685.New(i2c, 0x40)
	a.servos.Configure(pca9685.PWMConfig{Period: a.cfg.PeriodNs})

	a.oled = display.NewOLED(i2c, 0x3C)
	a.oled.ShowLine(0, "System Init...")
	a.oled.Display()

	a.driver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	a.driver.Stop()

	a.encL = encoder.NewHardwareEncoder(3, EncLA, EncLB)
	a.encR = encoder.NewHardwareEncoder(2, EncRA, EncRB)
	a.speed = car.NewSpeedController(a.cfg.Speed)

	ultrasonic.Register(trig, echo)
	ultrasonic.Trigger()

	a.tracker = tracking.NewTracker(tracking1, tracking2, tracking3, tracking4, tracking5)
	a.trackerPID = pid.New(a.cfg.Tracker.PID.Kp, a.cfg.Tracker.PID.Ki, a.cfg.Tracker.PID.Kd)
	a.trackerPID.SetMaxIntegral(a.cfg.Tracker.PID.MaxIntegral)

	a.ps2 = remote.NewPlayStation(clk, sel, cmd, dat)
	a.initPS2()

	a.mode = car.ModeManual
	a.uartCmd = make(chan protocol.Packet, 4)
	a.telemetryDiv = 10
	a.setServoAngle(a.cfg.UltrasonicChannel, 90)
}

func (a *app) initPS2() {
	for i := 0; i < 6; i++ {
		if a.ps2.ConfigGamepad(false, true) == 0 {
			return
		}
		time.Sleep(500 * time.Millisecond)
	}
	if a.oled != nil {
		a.oled.ShowLine(1, "No PS2")
		a.oled.Display()
	}
}

func (a *app) pollPS2() {
	if !a.ps2.ReadGamepad(false, 0) {
		a.conn = false
		// 失联时清空摇杆缓存，避免重新使能后按旧值驱动。
		a.stickX = 0
		a.stickY = 0
		led.High()
		if a.mode != car.ModeLink && (a.cfg.StopOnLinkLoss || a.mode == car.ModeManual) {
			a.ready = false
		}
		return
	}

	a.conn = true
	led.Low()

	if a.ps2.ButtonPressed(remote.PSB_L1) {
		a.mode = car.ModeManual
	}
	if a.ps2.ButtonPressed(remote.PSB_L2) {
		a.mode = car.ModeTracker
		a.trackerPID.Reset()
	}
	if a.ps2.ButtonPressed(remote.PSB_START) {
		a.ready = !a.ready
	}
	if a.ps2.ButtonPressed(remote.PSB_SELECT) {
		a.ready = false
		a.throttle = 0
		a.turn = 0
		a.clearLink()
	}
	if a.ps2.ButtonPressed(remote.PSB_TRIANGLE) {
		a.level += a.cfg.LevelStep
		if a.level > a.cfg.MaxLevel {
			a.level = a.cfg.MaxLevel
		}
	}
	if a.ps2.ButtonPressed(remote.PSB_CROSS) {
		a.level -= a.cfg.LevelStep
		if a.level < 0 {
			a.level = 0
		}
	}
	if a.ps2.Button(remote.PSB_R1) || a.ps2.Button(remote.PSB_R2) {
		a.level = 0
	}

	a.stickY = -a.ps2.GetStick(remote.PSS_RY)
	a.stickX = a.ps2.GetStick(remote.PSS_LX)
}

// speedTick 每 50ms 执行一次闭环速度更新。
func (a *app) speedTick() {
	if !a.ready {
		a.speed.SetTarget(0, 0)
		a.speed.Update(0, 0)
		a.driver.SetSpeed(0, 0)
		return
	}
	pwmL, pwmR := a.speed.Update(a.encL.Get(), a.encR.Get())
	a.driver.SetSpeed(pwmL, pwmR)
	if a.speed.Locked() {
		a.ready = false
		a.throttle = 0
		a.turn = 0
	}
}

func (a *app) stop() {
	a.speed.SetTarget(0, 0)
	a.driver.SetSpeed(0, 0)
}

func (a *app) control(now time.Time) {
	if !car.DriveAllowed(a.ready, a.conn, a.mode, a.cfg.StopOnLinkLoss) {
		a.throttle = 0
		a.turn = 0
		a.stop()
		return
	}

	switch a.mode {
	case car.ModeManual:
		a.throttle, a.turn = car.ManualOutput(a.stickY, a.stickX, false, car.ManualConfig{
			Level:               a.level,
			SteeringGainPct:     a.cfg.SteeringGainPct,
			ObstacleThrottleCap: a.cfg.ManualObstacleThrottleCap,
		})
	case car.ModeTracker:
		a.trkErr = a.tracker.GetErrors()
		a.throttle, a.turn = car.TrackerOutput(a.trkErr, a.level, a.trackerPID, a.cfg.Tracker)
	case car.ModeLink:
		if car.LinkExpired(now, a.lastLink, a.cfg.LinkTimeout) {
			a.mode = car.ModeManual
			a.ready = false
			a.throttle = 0
			a.turn = 0
		} else {
			a.throttle, a.turn = car.LinkOutput(a.linkThrottle, a.linkTurn)
		}
	default:
		a.mode = car.ModeManual
		a.ready = false
		a.throttle = 0
		a.turn = 0
	}

	if !a.ready {
		a.stop()
		return
	}
	left, right := car.ArcadeMix(a.throttle, a.turn)
	a.speed.SetTarget(left, right)
}

func (a *app) clearLink() {
	a.linkThrottle = 0
	a.linkTurn = 0
	a.lastLink = time.Time{}
}

func (a *app) sendTelemetry() {
	a.telemetrySeq++
	l, r := a.speed.Speeds()
	a.speedL = int16(l)
	a.speedR = int16(r)

	t := a.currentTelemetry()
	p := protocol.NewTelemetryPacket(a.telemetrySeq, t)
	var buf [protocol.MaxFrameLen]byte
	if n := p.Encode(buf[:]); n > 0 {
		uart.Write(buf[:n])
	}
}

func (a *app) currentTelemetry() protocol.Telemetry {
	flags := uint8(0)
	if a.ready {
		flags |= protocol.FlagReady
	}
	if a.conn {
		flags |= protocol.FlagPS2
	}
	if a.mode == car.ModeLink {
		flags |= protocol.FlagLink
	}
	trackerMask := a.tracker.GetMask()
	if trackerMask != 0 {
		flags |= protocol.FlagLineActive
	}

	dist := uint16(protocol.InvalidDistance)
	if a.dist >= 0 && a.dist <= 65534 {
		dist = uint16(a.dist)
	}

	return protocol.Telemetry{
		Mode:        uint8(a.mode),
		Flags:       flags,
		Throttle:    int8(a.throttle),
		Turn:        int8(a.turn),
		DistanceMM:  dist,
		IRMask:      0,
		TrackerMask: trackerMask,
		YawCentiDeg: 0,
		SpeedL:      a.speedL,
		SpeedR:      a.speedR,
	}
}

func (a *app) draw() {
	a.oled.Clear()
	a.oled.ShowLine(0, "Arcade M:"+tool.Itoa(int(a.mode)))
	a.oled.ShowLine(1, "Conn:"+tool.BoolStr(a.conn)+" Rdy:"+tool.BoolStr(a.ready))
	a.oled.ShowLine(2, "Dist:"+tool.Itoa(int(a.dist)))
	a.oled.ShowLine(3, "Thr:"+tool.Itoa(int(a.throttle))+" Turn:"+tool.Itoa(int(a.turn)))
	a.oled.ShowLine(4, "Lvl:"+tool.Itoa(int(a.level)))
	a.oled.ShowLine(5, "Err:"+tool.Itoa(int(a.trkErr)))
	a.oled.ShowLine(6, "T:"+a.tracker.GetPinState())
	a.oled.Display()
}

func (a *app) failSafe(msg string) {
	a.ready = false
	a.conn = false
	a.throttle = 0
	a.turn = 0
	a.dist = -1
	a.clearLink()
	a.stop()

	uart.Write([]byte("[STM32] " + msg + "\r\n"))
	if a.oled != nil {
		a.oled.Clear()
		a.oled.ShowLine(0, "Arcade")
		a.oled.ShowLine(1, msg)
		a.oled.Display()
	}

	tick := 0
	for {
		tick++
		a.handleUARTFailSafe()
		if tick%a.telemetryDiv == 0 {
			a.sendTelemetry()
		}
		time.Sleep(10 * time.Millisecond)
	}
}

// handleUARTFailSafe 只处理 Ping/Status/Stop/SetTelemetry；其余命令回 NotReady。
func (a *app) handleUARTFailSafe() {
	for {
		select {
		case p := <-a.uartCmd:
			a.executeFailSafe(p)
		default:
			return
		}
	}
}

func (a *app) executeFailSafe(p protocol.Packet) {
	switch p.Dev {
	case protocol.DevSystem:
		switch p.Cmd {
		case protocol.CmdSystemPing:
			a.sendResponse(p, protocol.ResultOK, nil)
		case protocol.CmdSystemStatus:
			t := a.currentTelemetry()
			pl := t.Payload()
			a.sendResponse(p, protocol.ResultOK, pl[:])
		case protocol.CmdSystemStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
			a.stop()
			a.sendResponse(p, protocol.ResultOK, nil)
		case protocol.CmdSystemSetTelemetry:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ms := int(binary.BigEndian.Uint16(p.Payload[0:2]))
			div := ms / 10
			if div < 1 {
				div = 1
			}
			if div > 100 {
				div = 100
			}
			a.telemetryDiv = div
			a.sendResponse(p, protocol.ResultOK, nil)
		default:
			a.sendResponse(p, protocol.ResultNotReady, nil)
		}
	case protocol.DevChassis:
		if p.Cmd == protocol.CmdChassisStop {
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
			a.stop()
			a.sendResponse(p, protocol.ResultOK, nil)
			return
		}
		a.sendResponse(p, protocol.ResultNotReady, nil)
	default:
		a.sendResponse(p, protocol.ResultNotReady, nil)
	}
}

func (a *app) uartReceiver() {
	parser := protocol.NewParser()
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				time.Sleep(time.Millisecond)
				continue
			}
			if p, ok := parser.Feed(b); ok {
				select {
				case a.uartCmd <- p:
				default:
				}
			}
		} else {
			time.Sleep(time.Millisecond)
		}
	}
}

func (a *app) handleUART(now time.Time) {
	for {
		select {
		case p := <-a.uartCmd:
			a.execute(p, now)
		default:
			return
		}
	}
}

func (a *app) execute(p protocol.Packet, now time.Time) {
	switch p.Dev {
	case protocol.DevSystem:
		switch p.Cmd {
		case protocol.CmdSystemStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
		case protocol.CmdSystemPing:
		case protocol.CmdSystemStatus:
			t := a.currentTelemetry()
			pl := t.Payload()
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSystemSetMode:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			switch car.Mode(p.Payload[0]) {
			case car.ModeManual:
				a.mode = car.ModeManual
			case car.ModeTracker:
				a.mode = car.ModeTracker
				a.trackerPID.Reset()
			case car.ModeLink:
				a.mode = car.ModeLink
				a.ready = true
				a.lastLink = now
				a.linkThrottle = 0
				a.linkTurn = 0
			default:
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
		case protocol.CmdSystemSetTelemetry:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			div := int(binary.BigEndian.Uint16(p.Payload[0:2])) / 10
			if div < 1 {
				div = 1
			}
			if div > 100 {
				div = 100
			}
			a.telemetryDiv = div
		case protocol.CmdSystemSetReady:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.ready = p.Payload[0] != 0
		case protocol.CmdSystemReset:
			a.ready = false
			a.mode = car.ModeManual
			a.throttle = 0
			a.turn = 0
			a.linkThrottle = 0
			a.linkTurn = 0
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevChassis:
		switch p.Cmd {
		case protocol.CmdChassisStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
		case protocol.CmdChassisSetDrive:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			a.linkThrottle = int16(int8(p.Payload[0]))
			a.linkTurn = int16(int8(p.Payload[1]))
			a.lastLink = now
		case protocol.CmdChassisSetWheel:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			left := int16(int8(p.Payload[0]))
			right := int16(int8(p.Payload[1]))
			a.linkThrottle, a.linkTurn = car.WheelToArcade(left, right)
			a.lastLink = now
		case protocol.CmdChassisSetPID:
			if p.Len < 6 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.trackerPID.Kp = int32(int16(binary.BigEndian.Uint16(p.Payload[0:2])))
			a.trackerPID.Ki = int32(int16(binary.BigEndian.Uint16(p.Payload[2:4])))
			a.trackerPID.Kd = int32(int16(binary.BigEndian.Uint16(p.Payload[4:6])))
			a.trackerPID.Reset()
		case protocol.CmdChassisSetLevel:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			lvl := int16(p.Payload[0])
			if lvl < 0 {
				lvl = 0
			}
			if lvl > a.cfg.MaxLevel {
				lvl = a.cfg.MaxLevel
			}
			a.level = lvl
		case protocol.CmdChassisSetSpeedPID:
			if p.Len < 6 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			kp := int32(int16(binary.BigEndian.Uint16(p.Payload[0:2])))
			ki := int32(int16(binary.BigEndian.Uint16(p.Payload[2:4])))
			kd := int32(int16(binary.BigEndian.Uint16(p.Payload[4:6])))
			if kp < 0 || ki < 0 || kd < 0 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.speed.SetPID(kp, ki, kd)
			a.cfg.Speed.Kp, a.cfg.Speed.Ki, a.cfg.Speed.Kd = kp, ki, kd
		case protocol.CmdChassisSetClosedLoop:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			enabled := p.Payload[0] != 0
			a.speed.SetEnabled(enabled)
			a.cfg.Speed.Enabled = enabled
		case protocol.CmdChassisSetMaxPulses:
			if p.Len < 4 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			left := int32(binary.BigEndian.Uint16(p.Payload[0:2]))
			right := int32(binary.BigEndian.Uint16(p.Payload[2:4]))
			if left == 0 || right == 0 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.speed.SetMaxPulses(left, right)
			a.cfg.Speed.MaxPulsesL, a.cfg.Speed.MaxPulsesR = left, right
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSteering:
		switch p.Cmd {
		case protocol.CmdSteeringSetAngle:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ch := p.Payload[0]
			if ch > 15 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(ch, int(p.Payload[1]))
		case protocol.CmdSteeringSetPulse:
			if p.Len < 3 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ch := p.Payload[0]
			if ch > 15 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			pulseUs := int(binary.BigEndian.Uint16(p.Payload[1:3]))
			a.setServoPulse(ch, pulseUs*1000)
		case protocol.CmdSteeringCenter:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ch := p.Payload[0]
			if ch > 15 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(ch, 90)
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSonar:
		switch p.Cmd {
		case protocol.CmdSonarRead:
			var pl [2]byte
			d := uint16(protocol.InvalidDistance)
			if a.dist >= 0 && a.dist <= 65534 {
				d = uint16(a.dist)
			}
			binary.BigEndian.PutUint16(pl[:], d)
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSonarSetServoAngle:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(a.cfg.UltrasonicChannel, int(p.Payload[0]))
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevTracker:
		if p.Cmd != protocol.CmdTrackerRead {
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}
		var pl [4]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(int16(a.trkErr)))
		binary.BigEndian.PutUint16(pl[2:4], a.tracker.GetMask())
		a.sendResponse(p, protocol.ResultOK, pl[:])
		return

	default:
		a.sendResponse(p, protocol.ResultBadCmd, nil)
		return
	}

	a.sendResponse(p, protocol.ResultOK, nil)
}

func (a *app) sendResponse(req protocol.Packet, result uint8, payload []byte) {
	var data [protocol.MaxPayload]byte
	data[0] = result
	n := 1
	if len(payload) > 0 {
		n += copy(data[1:], payload)
	}
	resp := protocol.NewPacket(protocol.TypeRsp, req.Dev, req.Cmd, req.Seq, data[:n])
	var buf [protocol.MaxFrameLen]byte
	if size := resp.Encode(buf[:]); size > 0 {
		uart.Write(buf[:size])
	}
}

func (a *app) setServoPulse(ch uint8, pulseNs int) {
	a.servos.SetPhased(ch, 0, car.PulseToTick(pulseNs, a.cfg.Servo))
}

func (a *app) setServoAngle(ch uint8, angle int) {
	a.setServoPulse(ch, car.ServoAnglePulse(angle, a.cfg.Servo))
}
