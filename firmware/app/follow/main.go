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

	// 二维云台配置与状态（目标角 + 10ms 平滑当前角）；pitchPulse 仅用于上位机脉宽直测模式。
	gimbalCfg = GimbalConfig{
		PitchMin:        PITCH_MIN_DEG,
		PitchMax:        PITCH_MAX_DEG,
		PitchCenter:     PITCH_CENTER_DEG,
		PitchTrim:       PITCH_TRIM_DEG,
		PitchInvert:     PITCH_INVERT,
		YawMin:          YAW_MIN_DEG,
		YawMax:          YAW_MAX_DEG,
		YawCenter:       YAW_CENTER_DEG,
		YawTrim:         YAW_TRIM_DEG,
		YawInvert:       YAW_INVERT,
		SlewDegPerTick:  GIMBAL_SLEW_DEG_PER_TICK,
		ManualStepTicks: GIMBAL_MANUAL_STEP_TICKS,
	}
	gimbal       = NewGimbal(gimbalCfg)
	pitchPulse   bool  // true 表示当前处于上位机 CMD_STEERING_PULSE 脉宽直测模式，跳过角度斜坡输出
	pitchPulseNs int32 // 脉宽直测模式下要写入 PCA9685 俯仰通道的目标脉宽（ns）
	pitchServo   = cachedServo{ch: pitchChannel}
	yawServo     = cachedServo{ch: yawChannel}

	followExt = apprun.AppExtension{
		OnSetup:          onGimbalSetup,
		OnClearOverrides: onGimbalClearOverrides,
		OnApplyDrive:     onGimbalApplyDrive,
		OnApplyAction:    onGimbalApplyAction,
		ServoTelemetry:   gimbalTelemetry,
		DrawOLED:         drawFollowOLED,
	}

	spec = apprun.AppSpec{
		Name:             "Follow",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] follow firmware booting\r\n",
		BootOLED:         "follow boot",
		Pins:             pins,
		Config:           cfg,
		MotorCalib:       motorCalib,
		MotorHasSTBY:     MOTOR_HAS_STBY,
		HasLine:          false,
		HasIR:            true,
		HasSonarServoPWM: HasSonarServoPWM,
		SonarServoChan:   sonarChannel,
		SonarServoTrimNs: sonarServoTrimNs,
		PauseOLEDOnAvoid: false,
		Ext:              &followExt,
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
	pitchServo.setAngle(p, pOut)
	yawServo.setAngle(p, yOut)
}

func onGimbalClearOverrides() {
	pitchPulse = false
	gimbal.Center(gimbalCfg)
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
		gimbal.Center(gimbalCfg)
	}

	pOut, yOut := gimbal.Step(gimbalCfg)
	if pitchPulse && control.HostAllows(st, control.PERM_TUNE) {
		pitchServo.setPulse(p, pitchPulseNs)
	} else {
		pitchServo.setAngle(p, pOut)
	}
	yawServo.setAngle(p, yOut)
}

func onGimbalApplyAction(p *apprun.Peripherals, a comm.Action) bool {
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		pitchPulse = false
		gimbal.SetTargetPitch(int(a.A), gimbalCfg)
		return true
	case comm.ACTION_STEERING_PULSE:
		pitchPulse = true
		pitchPulseNs = int32(clampInt(int(a.A), int(PITCH_MIN_PULSE_NS), int(PITCH_MAX_PULSE_NS)))
		deg := int((pitchPulseNs - 500_000) * 180 / 2_000_000)
		if gimbalCfg.PitchInvert {
			deg = 180 - deg
		}
		gimbal.SyncPitch(deg-gimbalCfg.PitchTrim, gimbalCfg)
		pitchServo.setPulse(p, pitchPulseNs)
		return true
	case comm.ACTION_STEERING_CENTER:
		pitchPulse = false
		gimbal.Center(gimbalCfg)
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

// cachedServo 封装单路云台舵机的 I2C1 抢占写入与模式感知缓存去重；
// OLED DMA 忙（EnterControl 返回 false）时直接跳过且不更新缓存，留待下一拍重试。
type cachedServo struct {
	ch      uint8
	cached  bool
	isPulse bool
	last    int32
}

func (s *cachedServo) write(p *apprun.Peripherals, isPulse bool, val int32) {
	if p.Servos == nil {
		return
	}
	if s.cached && s.isPulse == isPulse && val == s.last {
		return
	}
	if !i2cbus.EnterControl() {
		return
	}
	if isPulse {
		p.Servos.SetPulse(s.ch, val)
	} else {
		p.Servos.SetAngle(s.ch, int(val))
	}
	i2cbus.LeaveControl()
	s.last = val
	s.isPulse = isPulse
	s.cached = true
}

func (s *cachedServo) setAngle(p *apprun.Peripherals, angle int) {
	s.write(p, false, int32(clampInt(angle, 0, 180)))
}

func (s *cachedServo) setPulse(p *apprun.Peripherals, pulseNs int32) {
	s.write(p, true, pulseNs)
}

func drawFollowOLED(d *oled.Device, st *control.State, spec *apprun.AppSpec, p *apprun.Peripherals) {
	d.Clear()
	var buf [64]byte

	apprun.DrawOLEDHeader(d, &buf, st, spec, p)

	line := buf[:0]
	line = append(line, "Pit:"...)
	if pitchPulse {
		line = textfmt.AppendItoa(line, int(pitchPulseNs/1000))
		line = append(line, "us"...)
	} else {
		line = textfmt.AppendItoa(line, gimbal.CurPitch)
	}
	line = append(line, " Obs:"...)
	line = apprun.AppendBit(line, p.LastFrame.Flags&control.FLAG_OBSTACLE != 0)
	d.ShowLineBytes(3, line)

	apprun.DrawOLEDStatus(d, &buf, 4, st, spec, p)

	line = buf[:0]
	line = append(line, "Yaw:"...)
	line = textfmt.AppendItoa(line, gimbal.CurYaw)
	line = append(line, " Son:"...)
	line = textfmt.AppendItoa(line, int(p.SonarSrv.LastAngle))
	d.ShowLineBytes(7, line)
}
