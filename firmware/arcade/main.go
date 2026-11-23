// Arcade 正式固件：Manual / Tracker / Link，差速混控，无转向舵机/无 MPU。
//
//	tinygo build -target=bluepill -o /tmp/arcade.elf ./firmware/arcade
//	./scripts/flash.sh ./firmware/arcade
package main

import (
	"machine"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/comm"
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/motor"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oleddma"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tool"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tracking"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ultrasonic"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

var (
	pins = board.Arcade
	uart = pins.UART
	led  = pins.LED

	driver   *motor.TB6612
	oled     *oleddma.Device
	servoCtl *servo.Controller
	mailbox  protocol.Mailbox

	level       int16 = 40
	ready       bool
	teleOn      = true
	operateMode = control.ModeTracker
	teleSeq     uint8
)

func init() {
	board.DisableJTAG()
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	time.Sleep(time.Second)
	uart.Write([]byte("\r\n[Arcade] boot (refactor)\r\n"))
	if dwt.Enable() {
		uart.Write([]byte("[Arcade] DWT on\r\n"))
	}
	go uartRX()

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	oled = oleddma.New(machine.I2C1, 0x3C)
	oled.Init()
	oled.Clear()
	oled.ShowLine(0, "Arcade boot")
	oled.Flush()

	driver = motor.NewTB6612(motor.Config{
		PWM: board.MotorPWMTimer, PWMA: pins.PWMA, PWMB: pins.PWMB,
		AIN1: pins.AIN1, AIN2: pins.AIN2, BIN1: pins.BIN1, BIN2: pins.BIN2,
		HasSTBY: false, PeriodNs: motor.Period20kHz,
	})
	driver.Stop()

	servos := pca9685.New(machine.I2C1, 0x40)
	servos.Configure(pca9685.PWMConfig{Period: servo.PeriodNs})
	servoCtl = servo.New(&servos)
	servoCtl.SetAngle(servo.UltrasonicChannel, 90)

	ultrasonic.Register(pins.Trig, pins.Echo)
	tracker := tracking.NewTracker(pins.Tracking1, pins.Tracking2, pins.Tracking3, pins.Tracking4, pins.Tracking5)
	pid := control.New(300, 0, 800)
	pid.SetMaxIntegral(100_000)

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

	tickUI := time.NewTicker(100 * time.Millisecond)
	tickPS2 := time.NewTicker(50 * time.Millisecond)
	tickTrk := time.NewTicker(10 * time.Millisecond)
	defer tickUI.Stop()
	defer tickPS2.Stop()
	defer tickTrk.Stop()

	var conn, throttle, turn int16
	var trkErr, raw int32
	dist := int32(-1)

	for {
		drainLink()
		select {
		case <-tickUI.C:
			dist = ultrasonic.GetDistance()
			if teleOn {
				teleSeq++
				t := protocol.Telemetry{
					Mode: operateMode, Flags: flags(conn != 0),
					Throttle: int8(throttle), Turn: int8(turn),
					DistanceMM: distU16(dist), LineMask: tracker.Mask() & 0x1F,
				}
				sendFrame(protocol.EncodeTelemetry(t, teleSeq))
			}
			oled.Clear()
			oled.ShowLine(0, "Arcade M:"+tool.Itoa(int(operateMode)))
			oled.ShowLine(1, "R:"+strconv.FormatBool(ready)+" D:"+strconv.Itoa(int(dist)))
			oled.ShowLine(2, "Th:"+strconv.Itoa(int(throttle))+" Tu:"+strconv.Itoa(int(turn)))
			_ = oled.FlushAsync()
			oled.WaitIdle()

		case <-tickPS2.C:
			if pad.ReadGamepad(false, 0) {
				conn = 1
				if pad.Button(ps2.PSB_L1) {
					operateMode = control.ModeManual
				}
				if pad.Button(ps2.PSB_L2) {
					operateMode = control.ModeTracker
				}
				if pad.Button(ps2.PSB_START) {
					ready = !ready
				}
				if operateMode == control.ModeManual {
					throttle = -control.StickFromAxis(pad.Analog(ps2.PSS_LY)) * level / 100
					turn = control.StickFromAxis(pad.Analog(ps2.PSS_RX))
					apply(throttle, turn)
				}
			}

		case <-tickTrk.C:
			if operateMode == control.ModeTracker && ready {
				raw = tracker.GetErrors()
				trkErr = pid.Compute(0, raw)
				throttle = level
				turn = int16(trkErr / 100)
				if turn > 100 {
					turn = 100
				}
				if turn < -100 {
					turn = -100
				}
				apply(throttle, turn)
			}
		}
	}
}

func apply(throttle, turn int16) {
	if !ready && operateMode != control.ModeLink {
		driver.Stop()
		return
	}
	l, r := control.ArcadeMix(throttle, turn)
	driver.SetSpeed(l, r)
}

func flags(ps2OK bool) uint8 {
	var f uint8
	if ready {
		f |= 1
	}
	if ps2OK {
		f |= 2
	}
	if operateMode == control.ModeLink {
		f |= 1 << 6
	}
	return f
}

func distU16(d int32) uint16 {
	if d < 0 {
		return 0xFFFF
	}
	if d > 65534 {
		return 65534
	}
	return uint16(d)
}

func uartRX() {
	dec := protocol.NewDecoder()
	for {
		if uart.Buffered() == 0 {
			time.Sleep(time.Millisecond)
			continue
		}
		b, err := uart.ReadByte()
		if err != nil {
			continue
		}
		if f, ok := dec.Feed(b); ok {
			mailbox.Push(f)
		}
	}
}

func drainLink() {
	for {
		f, ok := mailbox.Pop()
		if !ok {
			return
		}
		act, rsp, has := comm.Handle(f)
		if has {
			sendFrame(rsp)
		}
		switch act.Kind {
		case comm.ActStop:
			ready = false
			driver.Stop()
		case comm.ActDrive:
			operateMode = control.ModeLink
			apply(act.Throttle, act.Turn)
		case comm.ActWheel:
			operateMode = control.ModeLink
			driver.SetSpeed(act.Left, act.Right)
		case comm.ActSonarServo:
			servoCtl.SetAngle(servo.UltrasonicChannel, int(act.Angle))
		case comm.ActSetMode:
			operateMode = act.Mode
		case comm.ActSetReady:
			if act.HasReady {
				ready = act.Ready
			}
		case comm.ActSetTelemetry:
			if act.HasTele {
				teleOn = act.TeleOn
			}
		}
	}
}

func sendFrame(f protocol.Frame) {
	var buf [protocol.MaxFrame]byte
	n := protocol.Encode(f, buf[:])
	if n > 0 {
		_, _ = uart.Write(buf[:n])
	}
}
