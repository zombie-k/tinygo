//go:build tinygo

package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"tinygo.org/x/drivers/pca9685"
)

var (
	ps2Rdr   apprun.PS2Reader
	sonarFlt apprun.SonarFilter
	encTrk   apprun.EncoderTracker
	dispRun  apprun.DisplayRunner

	drive  *motor.TB6612
	pca    pca9685.Dev
	servos *servo.Controller

	// 云台俯仰/水平只来自上位机命令。没收到或退出 Link 时保持正前 90°。
	pitchAngle   int = 90
	pitchPulse   bool
	pitchPulseNs int32
	pitchCached  bool
	lastPitchKey int32

	yawAngle   int = 90
	yawCached  bool
	lastYawKey int32
	sonarHeld  bool

	irLeft, irRight bool

	lastMode     control.Mode
	lastArmed    bool
	lastFailsafe bool
	lastReason   control.FailsafeReason

	lastInputs   control.Inputs
	lastFrame    control.DriveFrame
	telemetrySeq uint8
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
	board.DisableJTAG()

	encTrk.Left = encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
	encTrk.Right = encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
	encTrk.SignL = int32(cfg.Speed.EncoderSignL)
	encTrk.SignR = int32(cfg.Speed.EncoderSignR)
	sonarFlt.MaxGapMs = cfg.SonarValidWindowMs

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

	pins.IRLeft.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pins.IRRight.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	ps2Rdr.Pad = ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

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
	setYawAngle(90)
	setPitchAngle(90)

	d := oled.New(machine.I2C1, 0x3C)
	d.Init()
	d.ShowLineBytes(0, []byte("follow boot"))
	d.Flush()
	dispRun.Init(d, DRAW_INTERVAL_MS, FLUSH_INTERVAL_MS)
}

func configurePS2() {
	ps2Rdr.Configure()
}

func servicePS2Recovery(nowMs int64, armed bool) {
	ps2Rdr.Recover(nowMs, PS2_RECONFIG_INTERVAL_MS, armed)
}

func ReadInputs(tick uint32, nowMs int64) control.Inputs {
	var in control.Inputs
	in.NowMs = nowMs

	if tick%SONAR_TRIGGER_TICKS == 0 {
		if mm := sonar.TryRead(); mm >= 0 {
			sonarFlt.Push(mm, nowMs)
		}
		sonar.Trigger()
	}
	in.SonarMM, in.SonarValid = sonarFlt.Reading(nowMs, cfg.SonarValidWindowMs)

	ps2Rdr.ClearPressed()
	if tick%PS2_READ_TICKS == 0 {
		ps2Rdr.ReadFast(PS2_FAIL_LIMIT)
	}

	if tick%ENCODER_READ_TICKS == 0 {
		in.EncValid = encTrk.Read(int32(ENCODER_READ_TICKS * 10))
	}
	in.EncDeltaL, in.EncDeltaR = encTrk.DeltaL, encTrk.DeltaR
	in.EncLeft = int32(encTrk.CPSL)
	in.EncRight = int32(encTrk.CPSR)
	if tick%IR_READ_TICKS == 0 {
		irLeft = !pins.IRLeft.Get()
		irRight = !pins.IRRight.Get()
	}
	in.IRLeft = irLeft
	in.IRRight = irRight
	in.PS2 = ps2Rdr.Input(tick%PS2_READ_TICKS == 0)

	lastInputs = in
	return in
}

func ApplyDrive(st *control.State, f control.DriveFrame) {
	lastFrame = f
	if st.Armed && !st.Failsafe {
		drive.SetSpeed(f.PWML, f.PWMR)
	} else {
		drive.Stop()
	}

	if st.Mode != lastMode ||
		(st.Armed && !lastArmed && st.Mode != control.MODE_LINK) ||
		(st.Failsafe && (!lastFailsafe || lastReason != st.Reason)) {
		clearHostGimbal()
	}
	lastMode = st.Mode
	lastArmed = st.Armed
	lastFailsafe = st.Failsafe
	lastReason = st.Reason

	if servos == nil {
		return
	}
	holdSonarForward()
	if control.HostAllows(st, control.PERM_TUNE) {
		if pitchPulse {
			setPitchPulse(pitchPulseNs)
		} else {
			setPitchAngle(pitchAngle)
		}
		setYawAngle(yawAngle)
	} else {
		setPitchAngle(90)
		setYawAngle(90)
	}
}

func clearHostGimbal() {
	pitchPulse = false
	pitchAngle = 90
	pitchCached = false
	yawAngle = 90
	yawCached = false
}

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
		yawAngle = 90
		setPitchAngle(pitchAngle)
		setYawAngle(yawAngle)
	case comm.ACTION_GIMBAL_ANGLE:
		pitchPulse = false
		pitchAngle = int(a.A)
		yawAngle = int(a.B)
		setPitchAngle(pitchAngle)
		setYawAngle(yawAngle)
	}
}

// I2C1 统一策略（与 akeman/arcade/tt 一致）：OLED DMA 在途时跳过本拍舵机写入
// 且不更新缓存，下一 10ms 拍自动补写；DMA 超过 DMA_ABORT_MS（100ms）由 DisplayRunner 强断。
func clampYawAngle(angle int) int {
	if angle < YAW_MIN_DEG {
		return YAW_MIN_DEG
	}
	if angle > YAW_MAX_DEG {
		return YAW_MAX_DEG
	}
	return angle
}

func setYawAngle(angle int) {
	if servos == nil {
		return
	}
	angle = clampYawAngle(angle)
	yawAngle = angle
	key := int32(angle)
	if yawCached && key == lastYawKey {
		return
	}
	if dispRun.Busy() {
		return
	}
	servos.SetAngle(yawChannel, angle)
	lastYawKey = key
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
	if servos == nil || dispRun.Busy() {
		return
	}
	servos.SetAngle(sonarChannel, 90)
	sonarHeld = true
}

func clampPitchAngle(angle int) int {
	if angle < PITCH_MIN_DEG {
		return PITCH_MIN_DEG
	}
	if angle > PITCH_MAX_DEG {
		return PITCH_MAX_DEG
	}
	return angle
}

func clampPitchPulse(pulseNs int32) int32 {
	if pulseNs < PITCH_MIN_PULSE_NS {
		return PITCH_MIN_PULSE_NS
	}
	if pulseNs > PITCH_MAX_PULSE_NS {
		return PITCH_MAX_PULSE_NS
	}
	return pulseNs
}

func setPitchAngle(angle int) {
	if servos == nil {
		return
	}
	angle = clampPitchAngle(angle)
	pitchAngle = angle
	key := int32(angle)
	if pitchCached && !pitchPulse && key == lastPitchKey {
		return
	}
	if dispRun.Busy() {
		return
	}
	servos.SetAngle(pitchChannel, angle)
	lastPitchKey = key
	pitchCached = true
}

func setPitchPulse(pulseNs int32) {
	if servos == nil {
		return
	}
	pulseNs = clampPitchPulse(pulseNs)
	pitchPulseNs = pulseNs
	if pitchCached && pitchPulse && pulseNs == lastPitchKey {
		return
	}
	if dispRun.Busy() {
		return
	}
	servos.SetPulse(pitchChannel, pulseNs)
	lastPitchKey = pulseNs
	pitchCached = true
}

func SendTelemetry(st *control.State, seq uint8) {
	obs := lastFrame.Flags&control.FLAG_OBSTACLE != 0 ||
		(lastInputs.SonarValid && lastInputs.SonarMM >= 0 && lastInputs.SonarMM < cfg.ObstacleDistThresholdMM) ||
		lastInputs.IRLeft || lastInputs.IRRight
	apprun.SendTelemetry(writeTelemetryFrame, st, lastInputs, lastFrame, encTrk.CPSL, encTrk.CPSR, obs, seq)
}

func ServiceDisplay(nowMs int64, st *control.State) {
	dispRun.Service(nowMs, DRAW_INTERVAL_MS, FLUSH_INTERVAL_MS, DMA_ABORT_MS, func(d *oled.Device) {
		Draw(d, st)
	})
}
