// AkeMan 正式固件：Manual / Tracker / Auto / Link + TB6612 + PS2 + oleddma + DWT。
//
//	tinygo build -target=bluepill -o /tmp/akeman.elf ./firmware/akeman
//	./scripts/flash.sh ./firmware/akeman
package main

import (
	"machine"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/comm"
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/encoder"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/motor"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/mpu6050"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oleddma"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tool"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tracking"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ultrasonic"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

const (
	BitIrLeft  = 0
	BitIrRight = 1
)

var (
	pins = board.Akeman
	uart = pins.UART
	led  = pins.LED

	driver   *motor.TB6612
	oled     *oleddma.Device
	servoCtl *servo.Controller
	mpu      *mpu6050.Dev
	mailbox  protocol.Mailbox

	level       int16
	ready       bool
	teleOn      = true
	operateMode = control.ModeManual
	mpuYawDeg   int32
	irMask      uint32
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
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n[AkeMan] boot (refactor)\r\n"))

	if dwt.Enable() {
		uart.Write([]byte("[AkeMan] DWT on\r\n"))
	}
	go uartRX()

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 100_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	oled = oleddma.New(machine.I2C1, 0x3C)
	oled.Init()
	oled.Clear()
	oled.ShowLine(0, "AkeMan boot")
	oled.Flush()

	mpu = mpu6050.New(machine.I2C1)
	mpu.SetYawAxis(mpu6050.YawAxisY, 1)
	time.Sleep(2 * time.Second)
	mpu.Calibrate()

	driver = motor.NewTB6612(motor.Config{
		PWM: board.MotorPWMTimer, PWMA: pins.PWMA, PWMB: pins.PWMB,
		AIN1: pins.AIN1, AIN2: pins.AIN2, BIN1: pins.BIN1, BIN2: pins.BIN2,
		HasSTBY: false, PeriodNs: motor.Period20kHz,
	})
	driver.Stop()

	encL := encoder.NewHardwareEncoder(3, pins.EncLA, pins.EncLB)
	encR := encoder.NewHardwareEncoder(2, pins.EncRA, pins.EncRB)

	servos := pca9685.New(machine.I2C1, 0x40)
	servos.Configure(pca9685.PWMConfig{Period: servo.PeriodNs})
	servoCtl = servo.New(&servos)

	ultrasonic.Register(pins.Trig, pins.Echo)
	ultrasonic.Trigger()

	pins.IRLeft.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pins.IRRight.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	tracker := tracking.NewTracker(pins.Tracking1, pins.Tracking2, pins.Tracking3, pins.Tracking4, pins.Tracking5)
	trackerPID := control.New(300, 0, 800)
	trackerPID.SetMaxIntegral(100_000)

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	initPS2(pad)

	servoCtl.SetAngle(servo.TurnChannel, 90)
	servoCtl.SetAngle(servo.UltrasonicChannel, 90)

	tickUI := time.NewTicker(100 * time.Millisecond)
	tickAvoid := time.NewTicker(AvoidLoopInterval)
	tickPS2 := time.NewTicker(50 * time.Millisecond)
	tickTrk := time.NewTicker(10 * time.Millisecond)
	tickMPU := time.NewTicker(100 * time.Millisecond)
	defer tickUI.Stop()
	defer tickAvoid.Stop()
	defer tickPS2.Stop()
	defer tickTrk.Stop()
	defer tickMPU.Stop()

	var (
		conn, throttle, turn int16
		trkErr, raw          int32
		dist                 = int32(-1)
		lastTrig             = time.Now()
	)
	const preTrig = 47 * time.Millisecond

	for {
		next := lastTrig.Add(AvoidLoopInterval)
		if !isTriggered && time.Until(next) <= preTrig {
			ultrasonic.Trigger()
			isTriggered = true
		}
		drainLink()

		select {
		case <-tickUI.C:
			irMask = readIR()
			snap := protocol.Telemetry{
				Mode:       operateMode,
				Flags:      teleFlags(conn != 0),
				Throttle:   int8(throttle),
				Turn:       int8(turn),
				DistanceMM: distU16(dist),
				IRMask:     uint16(irMask),
				LineMask:   tracker.Mask() & 0x1F,
				YawCenti:   int16(mpu.GetYawCentiDeg()),
				EncL:       int16(encL.Get()),
				EncR:       int16(encR.Get()),
			}
			if teleOn {
				teleSeq++
				sendFrame(protocol.EncodeTelemetry(snap, teleSeq))
			}
			oled.Clear()
			oled.ShowLine(0, "AkeMan M:"+tool.Itoa(int(operateMode)))
			oled.ShowLine(1, "Rdy:"+strconv.FormatBool(ready)+" C:"+tool.Itoa(int(conn)))
			oled.ShowLine(2, "D:"+strconv.Itoa(int(dist))+" Y:"+strconv.Itoa(int(mpuYawDeg)))
			oled.ShowLine(3, "T:"+strconv.Itoa(int(throttle))+" U:"+strconv.Itoa(int(turn)))
			_ = oled.FlushAsync()
			oled.WaitIdle()

		case t := <-tickAvoid.C:
			lastTrig = t
			isTriggered = false
			dist = ultrasonic.GetDistance()
			irMask = readIR()
			handleModeAuto(int(conn), &throttle, irMask, dist, t)
			applyDrive(throttle, turn)

		case <-tickPS2.C:
			handlePS2(pad, &conn)
			irMask = readIR()
			handleManual(int(conn), pad, &throttle, &turn, irMask)
			applyDrive(throttle, turn)

		case <-tickTrk.C:
			handleTracker(tracker, &trkErr, trackerPID, &raw, &throttle, &turn)
			applyDrive(throttle, turn)

		case <-tickMPU.C:
			if mpu != nil {
				yaw, _, _, _, _, _, _ := mpu.Update()
				mpuYawDeg = yaw
			}
		}
	}
}

func applyDrive(throttle, turn int16) {
	if !ready && operateMode != control.ModeLink {
		driver.Stop()
		servoCtl.SetAngle(servo.TurnChannel, 90)
		return
	}
	left, right := control.AckermannMix(throttle, turn)
	driver.SetSpeed(left, right)
	// 前轮：turn -100..100 → 约 60..120°
	ang := 90 + int(turn)*30/100
	if ang < 60 {
		ang = 60
	}
	if ang > 120 {
		ang = 120
	}
	servoCtl.SetAngle(servo.TurnChannel, ang)
}

func readIR() uint32 {
	var m uint32
	if !pins.IRLeft.Get() {
		m |= 1 << BitIrLeft
	}
	if !pins.IRRight.Get() {
		m |= 1 << BitIrRight
	}
	return m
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

func teleFlags(ps2OK bool) uint8 {
	var f uint8
	if ready {
		f |= 1 << 0
	}
	if ps2OK {
		f |= 1 << 1
	}
	if avoidState != avoidNone {
		f |= 1 << 2
	}
	if mpu != nil {
		f |= 1 << 4
	}
	if operateMode == control.ModeLink {
		f |= 1 << 6
	}
	return f
}

func handlePS2(pad *ps2.PlayStation, conn *int16) {
	if !pad.ReadGamepad(false, 0) {
		return
	}
	*conn = 1
	led.Low()
	if pad.Button(ps2.PSB_L1) {
		operateMode = control.ModeManual
	}
	if pad.Button(ps2.PSB_L2) {
		operateMode = control.ModeTracker
	}
	if pad.Button(ps2.PSB_SQUARE) {
		operateMode = control.ModeAuto
	}
	if pad.Button(ps2.PSB_START) {
		ready = !ready
	}
	if pad.ButtonPressed(ps2.PSB_PAD_UP) {
		level += 10
		if level > 90 {
			level = 90
		}
	}
	if pad.ButtonPressed(ps2.PSB_PAD_DOWN) {
		level -= 10
		if level < 0 {
			level = 0
		}
	}
}

func handleManual(conn int, pad *ps2.PlayStation, throttle, turn *int16, mask uint32) {
	if operateMode != control.ModeManual || conn == 0 {
		return
	}
	*throttle = -control.StickFromAxis(pad.Analog(ps2.PSS_LY)) * level / 100
	*turn = control.StickFromAxis(pad.Analog(ps2.PSS_RX))
	_ = mask
}

func handleTracker(tr *tracking.Tracker, errp *int32, pid *control.Controller, raw *int32, throttle, turn *int16) {
	if operateMode != control.ModeTracker || !ready {
		return
	}
	*raw = tr.GetErrors()
	*errp = pid.Compute(0, *raw)
	*throttle = level
	*turn = int16(*errp / 100)
	if *turn > 100 {
		*turn = 100
	}
	if *turn < -100 {
		*turn = -100
	}
}

func setServoAngle(ch uint8, angle int) {
	servoCtl.SetAngle(ch, angle)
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
		applyAction(act)
	}
}

func applyAction(a comm.Action) {
	switch a.Kind {
	case comm.ActStop:
		ready = false
		driver.Stop()
	case comm.ActDrive:
		operateMode = control.ModeLink
		applyDrive(a.Throttle, a.Turn)
	case comm.ActWheel:
		operateMode = control.ModeLink
		driver.SetSpeed(a.Left, a.Right)
	case comm.ActSteerAngle:
		servoCtl.SetAngle(a.Channel, int(a.Angle))
	case comm.ActSonarServo:
		servoCtl.SetAngle(servo.UltrasonicChannel, int(a.Angle))
	case comm.ActSetMode:
		operateMode = a.Mode
	case comm.ActSetReady:
		if a.HasReady {
			ready = a.Ready
		}
	case comm.ActSetTelemetry:
		if a.HasTele {
			teleOn = a.TeleOn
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

func initPS2(pad *ps2.PlayStation) {
	oled.ShowLine(1, "PS2 find...")
	oled.Flush()
	for i := 0; i < 6; i++ {
		if pad.ReadGamepad(false, 0) {
			oled.ShowLine(1, "PS2 OK")
			oled.Flush()
			return
		}
		time.Sleep(200 * time.Millisecond)
	}
	oled.ShowLine(1, "PS2 miss")
	oled.Flush()
}
