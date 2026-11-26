//go:build tinygo

package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

var (
	pad           *ps2.PlayStation
	ps2Present    bool
	ps2OK         bool
	ps2FailCount  uint8
	ps2Buttons    uint16
	ps2Pressed    uint16
	ps2LX, ps2LY  int16
	ps2RX, ps2RY  int16
	lastPS2Config int64

	sonarMM int32
	sonarMs int64

	encLeft, encRight    *encoder.HardwareEncoder
	encDeltaL, encDeltaR int32
	encL, encR           int16
	encPrimed            bool

	drive  *motor.TB6612
	pca    pca9685.Dev
	servos *servo.Controller

	// 俯仰只来自上位机的角度命令。没收到之前保持前视 90°。
	// 不用驾驶帧里的 Steering：那是底盘转向，写到云台上会让车一转弯镜头就歪。
	pitchAngle   int = 90
	pitchPulse   bool
	pitchPulseNs int32
	pitchCached  bool
	lastPitchKey int32

	yawCached bool
	sonarHeld bool

	lastInputs   control.Inputs
	lastFrame    control.DriveFrame
	telemetrySeq uint8

	display      *oled.Device
	displayOK    bool
	displayFails uint8
	displayDirty bool
	lastDrawMs   = -DRAW_INTERVAL_MS
	lastFlushMs  = -FLUSH_INTERVAL_MS
	dmaStartMs   int64
)

func setup() {
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	drive = motor.NewTB6612(motor.Config{
		PWM:      board.MotorPWMTimer,
		PWMA:     pins.PWMA,
		PWMB:     pins.PWMB,
		AIN1:     pins.AIN1,
		AIN2:     pins.AIN2,
		BIN1:     pins.BIN1,
		BIN2:     pins.BIN2,
		STBY:     pins.STBY,
		HasSTBY:  MOTOR_HAS_STBY,
		PeriodNs: motor.PERIOD_20KHZ,
		Calib:    motorCalib,
	})
	drive.Stop()

	encLeft = encoder.NewHardwareEncoder(3, pins.EncLA, pins.EncLB)
	encRight = encoder.NewHardwareEncoder(2, pins.EncRA, pins.EncRB)

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

	// 红外低有效。遮挡时引脚被拉低，读的时候再取反。
	pins.IRLeft.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pins.IRRight.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	pad = ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)
	pca = pca9685.New(machine.I2C1, 0x40)
	pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	servos = servo.New(&pca)
	holdSonarForward()
	holdYawCenter()
	setPitchAngle(90)

	// OLED 在 0x3C，和 PCA9685 共用 I2C1。Init 阻塞刷一帧黑屏，再写一行启动字，
	// 这样 PS2 握手即使多花一点时间，屏幕上也已经能看出这是 follow。
	display = oled.New(machine.I2C1, 0x3C)
	display.Init()
	display.ShowLineBytes(0, []byte("follow boot"))
	display.Flush()
	displayOK = true
}

func configurePS2() {
	if pad.ConfigGamepad(false, false) == 0 {
		ps2Present = true
	}
}

func servicePS2Recovery(nowMs int64, armed bool) {
	if armed || ps2Present {
		return
	}
	if nowMs-lastPS2Config < PS2_RECONFIG_INTERVAL_MS {
		return
	}
	lastPS2Config = nowMs
	if pad.Reconfigure() == 0 {
		ps2Present = true
		ps2OK = true
		ps2FailCount = 0
	}
}

func ReadInputs(tick uint32, nowMs int64) control.Inputs {
	var in control.Inputs
	in.NowMs = nowMs
	ps2Pressed = 0
	if tick%PS2_READ_TICKS == 0 {
		readPS2()
	}
	if tick%SONAR_TRIGGER_TICKS == 0 {
		if mm := sonar.TryRead(); mm >= 0 {
			sonarMM = mm
			sonarMs = nowMs
		}
		sonar.Trigger()
	}
	if sonarMs > 0 && nowMs-sonarMs <= cfg.SonarValidWindowMs {
		in.SonarMM = sonarMM
		in.SonarValid = true
	} else {
		in.SonarMM = -1
	}
	if tick%ENCODER_READ_TICKS == 0 {
		in.EncValid = readEncoders()
	}
	in.EncDeltaL, in.EncDeltaR = encDeltaL, encDeltaR
	in.EncLeft = int32(encL)
	in.EncRight = int32(encR)
	in.IRLeft = !pins.IRLeft.Get()
	in.IRRight = !pins.IRRight.Get()
	in.PS2 = control.PS2Input{
		Attempted: tick%PS2_READ_TICKS == 0,
		Present:   ps2OK,
		LX:        ps2LX,
		LY:        ps2LY,
		RX:        ps2RX,
		RY:        ps2RY,
		Buttons:   ps2Buttons,
		Pressed:   ps2Pressed,
	}
	lastInputs = in
	return in
}

func readPS2() {
	if !pad.ReadGamepadFast() {
		ps2OK = false
		if ps2FailCount < PS2_FAIL_LIMIT {
			ps2FailCount++
		}
		if ps2FailCount >= PS2_FAIL_LIMIT {
			ps2Present = false
		}
		return
	}
	ps2OK = true
	ps2Present = true
	ps2FailCount = 0
	ps2Buttons = 0
	ps2Pressed = 0
	for _, mask := range ps2ButtonMasks {
		if pad.Down(mask) {
			ps2Buttons |= mask
		}
		if pad.Pressed(mask) {
			ps2Pressed |= mask
		}
	}
	ps2RX = pad.GetStick(ps2.PSS_RX)
	ps2RY = -pad.GetStick(ps2.PSS_RY)
	ps2LX = pad.GetStick(ps2.PSS_LX)
	ps2LY = pad.GetStick(ps2.PSS_LY)
}

var ps2ButtonMasks = [...]uint16{
	control.BTN_SELECT,
	control.BTN_START,
	control.BTN_L1,
	control.BTN_L2,
	control.BTN_R1,
	control.BTN_R2,
	control.BTN_TRIANGLE,
	control.BTN_CROSS,
	control.BTN_SQUARE,
}

func readEncoders() bool {
	if !encPrimed {
		encPrimed = true
		if encLeft != nil {
			encLeft.Get()
		}
		if encRight != nil {
			encRight.Get()
		}
		encDeltaL, encDeltaR = 0, 0
		encL, encR = 0, 0
		return false
	}
	if encLeft != nil {
		encDeltaL = encLeft.Get()
	}
	if encRight != nil {
		encDeltaR = encRight.Get()
	}
	encL = countsPerSec(encDeltaL)
	encR = countsPerSec(encDeltaR)
	return true
}

func countsPerSec(delta int32) int16 {
	v := delta * (1000 / int32(ENCODER_READ_TICKS*10))
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
}

// ApplyDrive 写电机，并把三路舵机收回本固件的规则：
// 超声永远正前，水平永远中位，俯仰只用上位机给的角度。
func ApplyDrive(st *control.State, f control.DriveFrame) {
	lastFrame = f
	if st.Armed && !st.Failsafe {
		drive.SetSpeed(f.PWML, f.PWMR)
	} else {
		drive.Stop()
	}
	if servos == nil {
		return
	}
	holdSonarForward()
	holdYawCenter()
	if pitchPulse {
		setPitchPulse(pitchPulseNs)
	} else {
		setPitchAngle(pitchAngle)
	}
}

func clearHostPitch() {
	pitchPulse = false
	pitchAngle = 90
	pitchCached = false
}

// ApplyAction 只接受俯仰。超声扫描命令丢掉，否则门控打到的就不是车头前方。
// 水平通道没有对应的协议命令，这里也不给它转。
func ApplyAction(a comm.Action) {
	if servos == nil {
		return
	}
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		pitchPulse = false
		pitchAngle = int(a.A)
		setPitchAngle(pitchAngle)
	case comm.ACTION_STEERING_PULSE:
		pitchPulse = true
		pitchPulseNs = a.A
		setPitchPulse(pitchPulseNs)
	case comm.ACTION_STEERING_CENTER:
		pitchPulse = false
		pitchAngle = 90
		setPitchAngle(pitchAngle)
	}
}

func i2cBusy() bool {
	return display != nil && display.Busy()
}

func holdYawCenter() {
	if yawCached || servos == nil {
		return
	}
	if i2cBusy() {
		return
	}
	i2cbus.RunControl(func() {
		servos.SetPulse(yawChannel, servo.MID_PULSE_NS)
	})
	yawCached = true
}

func holdSonarForward() {
	if sonarHeld {
		return
	}
	if !HasSonarServoPWM {
		sonarHeld = true
		return
	}
	if servos == nil || i2cBusy() {
		return
	}
	i2cbus.RunControl(func() {
		servos.SetAngle(sonarChannel, 90)
	})
	sonarHeld = true
}

func setPitchAngle(angle int) {
	if servos == nil {
		return
	}
	key := int32(angle)
	if pitchCached && !pitchPulse && key == lastPitchKey {
		return
	}
	if i2cBusy() {
		return
	}
	i2cbus.RunControl(func() {
		servos.SetAngle(pitchChannel, angle)
	})
	lastPitchKey = key
	pitchCached = true
}

func setPitchPulse(pulseNs int32) {
	if servos == nil {
		return
	}
	if pitchCached && pitchPulse && pulseNs == lastPitchKey {
		return
	}
	if i2cBusy() {
		return
	}
	i2cbus.RunControl(func() {
		servos.SetPulse(pitchChannel, pulseNs)
	})
	lastPitchKey = pulseNs
	pitchCached = true
}

func SendTelemetry(st *control.State, seq uint8) {
	var t protocol.Telemetry
	t.Mode = uint8(st.Mode)
	var flags uint8
	if st.Armed {
		flags |= 1 << 0
	}
	if st.PS2OK {
		flags |= 1 << 1
	}
	if lastFrame.Flags&control.FLAG_OBSTACLE != 0 ||
		(lastInputs.SonarValid && lastInputs.SonarMM >= 0 && lastInputs.SonarMM < cfg.ObstacleDistThresholdMM) ||
		lastInputs.IRLeft || lastInputs.IRRight {
		flags |= 1 << 3
	}
	if st.Mode == control.MODE_LINK {
		flags |= 1 << 6
	}
	if st.Failsafe {
		flags |= 1 << 7
	}
	t.Flags = flags
	t.Throttle = int8(lastFrame.Throttle)
	t.Turn = int8(lastFrame.Turn)
	if lastInputs.SonarValid && lastInputs.SonarMM >= 0 && lastInputs.SonarMM <= 0xFFFF {
		t.DistanceMM = uint16(lastInputs.SonarMM)
	} else {
		t.DistanceMM = 0xFFFF
	}
	if lastInputs.IRLeft {
		t.IRMask |= 1
	}
	if lastInputs.IRRight {
		t.IRMask |= 2
	}
	t.EncL = encL
	t.EncR = encR
	writeTelemetryFrame(protocol.EncodeTelemetry(t, seq))
}

// ServiceDisplay 每 250ms 重绘整屏，然后最多每 50ms 尝试 FlushAsync。
// 整帧 DMA 约 23ms。舵机和屏幕共用 I2C1，Busy 超过 100ms 就 AbortDMA，
// 避免总线锁死之后俯仰写不出去。连续 5 次启动失败则关掉显示，控制循环继续。
func ServiceDisplay(nowMs int64, st *control.State) {
	if !displayOK || display == nil {
		return
	}
	if display.Busy() && dmaStartMs != 0 && nowMs-dmaStartMs >= DMA_ABORT_MS {
		oled.AbortDMA()
		dmaStartMs = 0
	}
	if nowMs-lastDrawMs >= DRAW_INTERVAL_MS {
		lastDrawMs = nowMs
		Draw(display, st)
		displayDirty = true
	}
	if !displayDirty || nowMs-lastFlushMs < FLUSH_INTERVAL_MS {
		return
	}
	lastFlushMs = nowMs
	if display.FlushAsync() {
		dmaStartMs = nowMs
		displayDirty = false
		displayFails = 0
		return
	}
	if display.Busy() {
		return
	}
	dmaStartMs = 0
	if displayFails < 255 {
		displayFails++
		if displayFails >= 5 {
			displayOK = false
		}
	}
}
