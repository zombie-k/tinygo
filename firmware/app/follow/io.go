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
	"github.com/zombie-k/tinygo/pkg/protocol"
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

	// 二维云台状态（目标角 + 10ms 平滑当前角）；pitchPulse 仅用于上位机脉宽直测模式。
	gimbal    = NewGimbal()
	gimbalCfg = GimbalConfig{
		PitchMin:        PITCH_MIN_DEG,
		PitchMax:        PITCH_MAX_DEG,
		PitchTrim:       PITCH_TRIM_DEG,
		PitchInvert:     PITCH_INVERT,
		YawMin:          YAW_MIN_DEG,
		YawMax:          YAW_MAX_DEG,
		YawTrim:         YAW_TRIM_DEG,
		YawInvert:       YAW_INVERT,
		SlewDegPerTick:  GIMBAL_SLEW_DEG_PER_TICK,
		ManualStepTicks: GIMBAL_MANUAL_STEP_TICKS,
	}
	pitchPulse   bool
	pitchPulseNs int32
	pitchCached  bool
	lastPitchKey int32

	yawCached  bool
	lastYawKey int32

	lastSonarAngle   int16 = control.SONAR_CENTER_DEG
	sonarAngleSet    bool
	sonarMuteUntilMs int64
	hostSonarAngle   int16 = control.SONAR_CENTER_DEG
	hostSonarActive  bool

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
	setSonarAngle(control.SONAR_CENTER_DEG)
	pOut, yOut := gimbal.Step(gimbalCfg)
	writePitchAngle(pOut)
	writeYawAngle(yOut)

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

	if servos == nil {
		return
	}
	hostTune := control.HostAllows(st, control.PERM_TUNE)
	sonarAng := f.SonarAngle
	if hostTune && hostSonarActive {
		sonarAng = hostSonarAngle
	}
	if sonarAng >= 0 {
		setSonarAngle(sonarAng)
	}
	switch {
	case st.Mode == control.MODE_RC:
		// 手动模式允许用 PS2 十字键（Up/Down/Left/Right）与 Circle/R3 实时手摇测试二维云台，
		// 即使未武装或急停后也可安全标定限位与排线余量；进入 Failsafe 的边沿已在上方 clearHostOverrides() 归中。
		if lastInputs.PS2.Present {
			if lastInputs.PS2.Buttons&gimbalDPadMask != 0 ||
				lastInputs.PS2.Pressed&gimbalCenterMask != 0 {
				pitchPulse = false
			}
			gimbal.UpdateManual(lastInputs.PS2.Buttons, lastInputs.PS2.Pressed, gimbalCfg)
		}
	case st.Mode == control.MODE_OFFBOARD:
		// Offboard 模式下由上位机 CMD_STEERING_ANGLE / CMD_STEERING_GIMBAL 更新目标角。
	default:
		pitchPulse = false
		gimbal.Center()
	}

	pOut, yOut := gimbal.Step(gimbalCfg)
	if pitchPulse && control.HostAllows(st, control.PERM_TUNE) {
		writePitchPulse(pitchPulseNs)
	} else {
		writePitchAngle(pOut)
	}
	writeYawAngle(yOut)
}

func clearHostGimbal() {
	pitchPulse = false
	gimbal.Center()
}

func clearHostOverrides() {
	hostSonarActive = false
	clearHostGimbal()
}

func ApplyAction(a comm.Action) {
	if servos == nil {
		return
	}
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		pitchPulse = false
		gimbal.SetTargetPitch(int(a.A), gimbalCfg)
	case comm.ACTION_STEERING_PULSE:
		pitchPulse = true
		pitchPulseNs = clampPitchPulse(a.A)
		writePitchPulse(pitchPulseNs)
	case comm.ACTION_STEERING_CENTER:
		pitchPulse = false
		gimbal.Center()
	case comm.ACTION_GIMBAL_ANGLE:
		pitchPulse = false
		gimbal.SetTargetPitch(int(a.A), gimbalCfg)
		gimbal.SetTargetYaw(int(a.B), gimbalCfg)
	case comm.ACTION_SONAR_ANGLE:
		hostSonarAngle = int16(clampInt(int(a.A), 0, 180))
		hostSonarActive = true
		setSonarAngle(hostSonarAngle)
	}
}

// I2C1 统一策略（与 akeman/arcade/tt 一致）：OLED DMA 在途时跳过本拍舵机写入
// 且不更新缓存，下一 10ms 拍自动补写；DMA 超过 DMA_ABORT_MS（100ms）由 DisplayRunner 强断。
func writeYawAngle(angle int) {
	if servos == nil {
		return
	}
	angle = clampInt(angle, 0, 180)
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

func setSonarAngle(angle int16) {
	if !HasSonarServoPWM || servos == nil || dispRun.Busy() {
		return
	}
	angle = int16(clampInt(int(angle), 0, 180))
	diff := angle - lastSonarAngle
	if diff < 0 {
		diff = -diff
	}
	// 2° 防抖死区（回到正中 90° 时除外），防止摇杆微抖频繁刷写 I2C1 并反复清空超声中值滤波。
	if sonarAngleSet && (diff == 0 || (diff < 2 && angle != control.SONAR_CENTER_DEG)) {
		return
	}
	servos.SetAngle(sonarChannel, int(angle))
	lastSonarAngle = angle
	sonarAngleSet = true
	// 声呐舵机转到新角度（>=5°）后清空旧角度中值滤波，并按转角线性屏蔽运动中回波。
	if diff >= 5 {
		sonarFlt.Reset()
		sonarMuteUntilMs = lastInputs.NowMs + apprun.SonarMuteMs(diff, SONAR_SERVO_BASE_MS, SONAR_SERVO_MS_PER_DEG, SONAR_MUTE_MAX_MS)
	}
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

func writePitchAngle(angle int) {
	if servos == nil {
		return
	}
	angle = clampInt(angle, 0, 180)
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

func writePitchPulse(pulseNs int32) {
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
	sonDeg := protocol.ANGLE_INVALID
	if HasSonarServoPWM {
		sonDeg = uint8(clampInt(int(lastSonarAngle), 0, 180))
	}
	servosSnap := apprun.ServoSnapshot{
		PitchDeg:     uint8(clampInt(gimbal.CurPitch, 0, 180)),
		YawDeg:       uint8(clampInt(gimbal.CurYaw, 0, 180)),
		SonarDeg:     sonDeg,
		HasGimbalYaw: true,
	}
	apprun.SendTelemetry(writeTelemetryFrame, st, lastInputs, lastFrame, encTrk.CPSL, encTrk.CPSR, obs, servosSnap, seq)
}

func ServiceDisplay(nowMs int64, st *control.State) {
	dispRun.ServiceWithState(nowMs, DRAW_INTERVAL_MS, FLUSH_INTERVAL_MS, DMA_ABORT_MS, true, st, Draw)
}
