//go:build tinygo

// Command follow 是行人跟随差速固件入口：复用 apprun.App 通用运行时，仅挂载二维云台特化扩展。
package main

import (
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

var (
	app apprun.App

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
	pitchPulse   bool  // true 表示当前处于上位机 CMD_STEERING_PULSE 脉宽直测模式，跳过角度斜坡输出
	pitchPulseNs int32 // 脉宽直测模式下要写入 PCA9685 俯仰通道的目标脉宽（ns）
	pitchCached  bool  // 俯仰通道是否已有上次写入缓存（用于去重避免重复 I2C 事务）
	lastPitchKey int32 // 上次写入俯仰通道的值（角度模式下为 0..180°，脉宽模式下为 ns）
	yawCached    bool  // 水平通道是否已有上次写入缓存
	lastYawKey   int32 // 上次写入水平通道的角度值（0..180°）

	followExt = apprun.AppExtension{
		OnSetup:          onGimbalSetup,
		OnClearOverrides: onGimbalClearOverrides,
		OnApplyDrive:     onGimbalApplyDrive,
		OnApplyAction:    onGimbalApplyAction,
		ServoTelemetry:   gimbalTelemetry,
		DrawOLED:         drawFollowOLED,
	}

	spec = apprun.AppSpec{
		Name:                  "Follow",
		Version:               FIRMWARE_VERSION,
		BootBanner:            "\r\n[STM32] follow firmware booting\r\n",
		BootOLED:              "follow boot",
		Pins:                  pins,
		Config:                cfg,
		MotorCalib:            motorCalib,
		MotorHasSTBY:          MOTOR_HAS_STBY,
		HasLine:               false,
		HasIR:                 true,
		HasSonarServoPWM:      HasSonarServoPWM,
		SonarServoChan:        sonarChannel,
		PauseOLEDOnAvoid:      false,
		PS2ReadTicks:          PS2_READ_TICKS,
		IRReadTicks:           IR_READ_TICKS,
		SonarTriggerTicks:     SONAR_TRIGGER_TICKS,
		EncoderReadTicks:      ENCODER_READ_TICKS,
		PS2ReconfigIntervalMs: PS2_RECONFIG_INTERVAL_MS,
		PS2FailLimit:          PS2_FAIL_LIMIT,
		TelemetryIntervalMs:   TELEMETRY_INTERVAL_MS,
		DrawIntervalMs:        DRAW_INTERVAL_MS,
		FlushIntervalMs:       FLUSH_INTERVAL_MS,
		DMAAbortMs:            DMA_ABORT_MS,
		SonarServoBaseMs:      SONAR_SERVO_BASE_MS,
		SonarServoMsPerDeg:    SONAR_SERVO_MS_PER_DEG,
		SonarMuteMaxMs:        SONAR_MUTE_MAX_MS,
		Ext:                   &followExt,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(&spec)
}

func onGimbalSetup(p *apprun.Peripherals) {
	pOut, yOut := gimbal.Step(gimbalCfg)
	writePitchAngle(p, pOut)
	writeYawAngle(p, yOut)
}

func onGimbalClearOverrides() {
	pitchPulse = false
	gimbal.Center()
}

func onGimbalApplyDrive(p *apprun.Peripherals, st *control.State, in control.Inputs, _ control.DriveFrame) {
	switch st.Mode {
	case control.MODE_RC:
		if in.PS2.Attempted && in.PS2.Present {
			if in.PS2.Buttons&gimbalDPadMask != 0 || in.PS2.Pressed&gimbalCenterMask != 0 {
				pitchPulse = false
			}
			gimbal.UpdateManual(in.PS2.Buttons, in.PS2.Pressed, gimbalCfg)
		}
	case control.MODE_OFFBOARD:
	default:
		pitchPulse = false
		gimbal.Center()
	}

	pOut, yOut := gimbal.Step(gimbalCfg)
	if pitchPulse && control.HostAllows(st, control.PERM_TUNE) {
		writePitchPulse(p, pitchPulseNs)
	} else {
		writePitchAngle(p, pOut)
	}
	writeYawAngle(p, yOut)
}

func onGimbalApplyAction(p *apprun.Peripherals, a comm.Action) bool {
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		pitchPulse = false
		gimbal.SetTargetPitch(int(a.A), gimbalCfg)
		return true
	case comm.ACTION_STEERING_PULSE:
		pitchPulse = true
		pitchPulseNs = clampPitchPulse(a.A)
		deg := int((pitchPulseNs - 500_000) * 180 / 2_000_000)
		if gimbalCfg.PitchInvert {
			deg = 180 - deg
		}
		gimbal.SyncPitch(deg-gimbalCfg.PitchTrim, gimbalCfg)
		writePitchPulse(p, pitchPulseNs)
		return true
	case comm.ACTION_STEERING_CENTER:
		pitchPulse = false
		gimbal.Center()
		return true
	case comm.ACTION_GIMBAL_ANGLE:
		pitchPulse = false
		gimbal.SetTargetPitch(int(a.A), gimbalCfg)
		gimbal.SetTargetYaw(int(a.B), gimbalCfg)
		return true
	default:
		return false
	}
}

func gimbalTelemetry(base apprun.ServoSnapshot) apprun.ServoSnapshot {
	base.PitchDeg = uint8(clampInt(gimbal.CurPitch, 0, 180))
	base.YawDeg = uint8(clampInt(gimbal.CurYaw, 0, 180))
	base.HasGimbalYaw = true
	return base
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

func writePitchAngle(p *apprun.Peripherals, angle int) {
	if p.Servos == nil {
		return
	}
	angle = clampInt(angle, 0, 180)
	key := int32(angle)
	if pitchCached && !pitchPulse && key == lastPitchKey {
		return
	}
	if !i2cbus.EnterControl() {
		return
	}
	p.Servos.SetAngle(pitchChannel, angle)
	i2cbus.LeaveControl()
	lastPitchKey = key
	pitchCached = true
}

func writePitchPulse(p *apprun.Peripherals, pulseNs int32) {
	if p.Servos == nil {
		return
	}
	pulseNs = clampPitchPulse(pulseNs)
	pitchPulseNs = pulseNs
	if pitchCached && pitchPulse && pulseNs == lastPitchKey {
		return
	}
	if !i2cbus.EnterControl() {
		return
	}
	p.Servos.SetPulse(pitchChannel, pulseNs)
	i2cbus.LeaveControl()
	lastPitchKey = pulseNs
	pitchCached = true
}

func writeYawAngle(p *apprun.Peripherals, angle int) {
	if p.Servos == nil {
		return
	}
	angle = clampInt(angle, 0, 180)
	key := int32(angle)
	if yawCached && key == lastYawKey {
		return
	}
	if !i2cbus.EnterControl() {
		return
	}
	p.Servos.SetAngle(yawChannel, angle)
	i2cbus.LeaveControl()
	lastYawKey = key
	yawCached = true
}

func drawFollowOLED(d *oled.Device, st *control.State, spec *apprun.AppSpec, p *apprun.Peripherals) {
	d.Clear()
	in := p.LastInputs
	frame := p.LastFrame
	var buf [64]byte

	line := buf[:0]
	line = append(line, spec.Name...)
	line = append(line, ' ')
	line = append(line, apprun.ModeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, apprun.ArmedName(st.Armed)...)
	d.ShowLineBytes(0, line)

	line = buf[:0]
	line = append(line, "D:"...)
	line = apprun.AppendDistance(line, in)
	line = append(line, " IR:"...)
	line = apprun.AppendBit(line, in.IRLeft)
	line = append(line, '/')
	line = apprun.AppendBit(line, in.IRRight)
	d.ShowLineBytes(1, line)

	line = buf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendItoa(line, int(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	d.ShowLineBytes(2, line)

	line = buf[:0]
	line = append(line, "Pit:"...)
	if pitchPulse {
		line = textfmt.AppendItoa(line, int(pitchPulseNs/1000))
		line = append(line, "us"...)
	} else {
		line = textfmt.AppendItoa(line, gimbal.CurPitch)
	}
	line = append(line, " Obs:"...)
	line = apprun.AppendBit(line, frame.Flags&control.FLAG_OBSTACLE != 0)
	d.ShowLineBytes(3, line)

	line = buf[:0]
	line = append(line, "Enc L:"...)
	line = textfmt.AppendItoa(line, int(p.Enc.CPSL))
	line = append(line, " R:"...)
	line = textfmt.AppendItoa(line, int(p.Enc.CPSR))
	d.ShowLineBytes(4, line)

	line = buf[:0]
	line = append(line, "PS2:"...)
	line = apprun.AppendBit(line, p.PS2.OK)
	line = append(line, " Link:"...)
	line = apprun.AppendBit(line, st.Mode == control.MODE_OFFBOARD)
	line = append(line, " FS:"...)
	line = apprun.AppendBit(line, st.Failsafe)
	d.ShowLineBytes(5, line)

	line = buf[:0]
	line = append(line, spec.Version...)
	line = append(line, ' ')
	line = append(line, apprun.ReasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = apprun.AppendBit(line, st.Speed.Enabled())
	d.ShowLineBytes(6, line)

	line = buf[:0]
	line = append(line, "Yaw:"...)
	line = textfmt.AppendItoa(line, gimbal.CurYaw)
	line = append(line, " Son:"...)
	line = textfmt.AppendItoa(line, int(p.SonarSrv.LastAngle))
	d.ShowLineBytes(7, line)
}
