// 外设与 IO（arcade）：委托 apprun 管理 PS2/编码器/超声中值滤波/OLED DMA/遥测。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/line"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

var (
	ps2Rdr   apprun.PS2Reader
	sonarFlt apprun.SonarFilter
	encTrk   apprun.EncoderTracker
	dispRun  apprun.DisplayRunner

	lineBits [5]bool

	drive      *motor.TB6612
	pca        pca9685.Dev
	servos     *servo.Controller
	lineSensor *line.Sensor

	lastSonarAngle   int16 = control.SONAR_CENTER_DEG
	sonarAngleSet    bool
	sonarMuteUntilMs int64

	hostSonarAngle  int16
	hostSonarActive bool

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
	// TIM4.Channel 会读写 AFIO_MAPR，必须在电机初始化后再次关闭 JTAG 以保护 PA15/PB3/PB4 循迹脚。
	board.DisableJTAG()

	lineSensor = line.NewSensor(
		pins.Tracking1, pins.Tracking2, pins.Tracking3,
		pins.Tracking4, pins.Tracking5)

	encTrk.Left = encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
	encTrk.Right = encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
	encTrk.SignL = int32(cfg.Speed.EncoderSignL)
	encTrk.SignR = int32(cfg.Speed.EncoderSignR)
	sonarFlt.MaxGapMs = cfg.SonarValidWindowMs

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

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
	setSonarAngle(90)

	d := oled.New(machine.I2C1, 0x3C)
	d.Init()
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
		mm := sonar.TryRead()
		if nowMs >= sonarMuteUntilMs {
			if mm >= 0 {
				sonarFlt.Push(mm, nowMs)
			}
			sonar.Trigger()
		}
	}
	in.SonarMM, in.SonarValid = sonarFlt.Reading(nowMs, cfg.SonarValidWindowMs)

	ps2Rdr.ClearPressed()
	if tick%PS2_READ_TICKS == 0 {
		ps2Rdr.ReadFast(PS2_FAIL_LIMIT)
	}

	raw := lineSensor.Read()
	for i := range raw {
		lineBits[i] = !raw[i]
	}
	in.Line = lineBits

	if tick%ENCODER_READ_TICKS == 0 {
		in.EncValid = encTrk.Read(int32(ENCODER_READ_TICKS * 10))
	}
	in.EncDeltaL, in.EncDeltaR = encTrk.DeltaL, encTrk.DeltaR
	in.EncLeft = int32(encTrk.CPSL)
	in.EncRight = int32(encTrk.CPSR)

	in.IRLeft = false
	in.IRRight = false
	in.IMUOK = false
	in.PS2 = ps2Rdr.Input(tick%PS2_READ_TICKS == 0)

	lastInputs = in
	return in
}

func ApplyDrive(st *control.State, f control.DriveFrame) {
	lastFrame = f

	if st.Armed && !st.Failsafe {
		if f.Flags&control.FLAG_BRAKE != 0 {
			drive.Brake()
		} else {
			drive.SetSpeed(f.PWML, f.PWMR)
		}
	} else {
		drive.Stop()
	}

	if st.Mode != lastMode ||
		(st.Armed && !lastArmed && st.Mode != control.MODE_OFFBOARD) ||
		(st.Failsafe && (!lastFailsafe || lastReason != st.Reason)) {
		clearHostOverrides()
	}
	lastMode = st.Mode
	lastArmed = st.Armed
	lastFailsafe = st.Failsafe
	lastReason = st.Reason

	hostTune := control.HostAllows(st, control.PERM_TUNE)

	sonarAng := f.SonarAngle
	if hostTune && hostSonarActive {
		sonarAng = hostSonarAngle
	}
	if sonarAng >= 0 {
		setSonarAngle(sonarAng)
	}
}

func clearHostOverrides() {
	hostSonarActive = false
}

func setSonarAngle(angle int16) {
	if dispRun.Busy() {
		return
	}
	diff := angle - lastSonarAngle
	if diff < 0 {
		diff = -diff
	}
	// 2° 防抖死区（回到正中 90° 时除外），防止摇杆微抖频繁刷写 I2C1 并反复清空超声中值滤波。
	if sonarAngleSet && (diff == 0 || (diff < 2 && angle != 90)) {
		return
	}
	servos.SetAngle(SONAR_SERVO_CHANNEL, int(angle))
	lastSonarAngle = angle
	sonarAngleSet = true
	if diff >= 5 {
		sonarFlt.Reset()
		sonarMuteUntilMs = lastInputs.NowMs + apprun.SonarMuteMs(diff, SONAR_SERVO_BASE_MS, SONAR_SERVO_MS_PER_DEG, SONAR_MUTE_MAX_MS)
	}
}

func ApplyAction(a comm.Action) {
	if a.Kind == comm.ACTION_SONAR_ANGLE {
		hostSonarAngle = int16(a.A)
		hostSonarActive = true
		setSonarAngle(hostSonarAngle)
	}
}

func SendTelemetry(st *control.State, seq uint8) {
	sonDeg := uint8(90)
	if sonarAngleSet && lastSonarAngle >= 0 && lastSonarAngle <= 180 {
		sonDeg = uint8(lastSonarAngle)
	}
	servosSnap := apprun.ServoSnapshot{
		PitchDeg: protocol.ANGLE_INVALID,
		YawDeg:   protocol.ANGLE_INVALID,
		SonarDeg: sonDeg,
	}
	apprun.SendTelemetry(writeFrame, st, lastInputs, lastFrame, encTrk.CPSL, encTrk.CPSR, obstacle(), servosSnap, seq)
}

func obstacle() bool {
	if lastFrame.Flags&control.FLAG_OBSTACLE != 0 {
		return true
	}
	return lastInputs.SonarValid && lastInputs.SonarMM >= 0 &&
		lastInputs.SonarMM < cfg.ObstacleDistThresholdMM
}

func writeFrame(f protocol.Frame) {
	apprun.WriteFrame(uart, f)
}

func ServiceDisplay(nowMs int64, st *control.State) {
	dispRun.ServiceWithState(nowMs, DRAW_INTERVAL_MS, FLUSH_INTERVAL_MS, DMA_ABORT_MS, true, st, Draw)
}
