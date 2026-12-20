//go:build tinygo

package apprun

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// DrawOLED 根据编译期能力掩码 caps 分发绘制 8 行 OLED 调试界面：
//   - CAP_GIMBAL：渲染二维云台布局（Pit/Obs + 状态 3 行 + Yaw/Son）；
//   - 其余底盘：渲染通用布局（Lv/T + E/Trk + 状态 3 行），并在 CAP_STEER_SERVO 车型展示 AK/AR 策略。
func DrawOLED(caps control.Caps, d *oled.Device, st *control.State, spec *AppSpec, p *Peripherals) {
	if caps&control.CAP_GIMBAL != 0 {
		drawGimbalOLED(caps, d, st, spec, p)
		return
	}
	drawStandardOLED(caps, d, st, spec, p)
}

func drawOLEDHeader(caps control.Caps, d *oled.Device, buf *[64]byte, st *control.State, spec *AppSpec, p *Peripherals) {
	in := p.LastInputs
	frame := p.LastFrame

	line := buf[:0]
	line = append(line, spec.Name...)
	line = append(line, ' ')
	line = append(line, ModeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, ArmedName(st.Armed)...)
	d.ShowLineBytes(0, line)

	line = buf[:0]
	line = append(line, "D:"...)
	line = AppendDistance(line, in)
	line = append(line, " IR:"...)
	line = AppendBit(line, in.IRLeft)
	if caps&control.CAP_IMU == 0 {
		line = append(line, '/')
	}
	line = AppendBit(line, in.IRRight)
	if caps&control.CAP_IMU != 0 {
		line = append(line, " Y:"...)
		line = textfmt.AppendItoa(line, int(in.YawCentiDeg/100))
	}
	d.ShowLineBytes(1, line)

	line = buf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendItoa(line, int(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	if caps&control.CAP_STEER_SERVO != 0 {
		if st.Steer == control.STEER_ACKERMANN {
			line = append(line, " AK"...)
		} else {
			line = append(line, " AR"...)
		}
	}
	d.ShowLineBytes(2, line)
}

func drawOLEDStatus(caps control.Caps, d *oled.Device, buf *[64]byte, startRow int, st *control.State, spec *AppSpec, p *Peripherals) {
	in := p.LastInputs

	line := buf[:0]
	line = append(line, "Enc L:"...)
	if caps&control.CAP_ENCODERS != 0 {
		line = textfmt.AppendItoa(line, int(p.Enc.CPSL))
		line = append(line, " R:"...)
		line = textfmt.AppendItoa(line, int(p.Enc.CPSR))
	} else {
		line = append(line, "0 R:0"...)
	}
	d.ShowLineBytes(startRow, line)

	line = buf[:0]
	if caps&control.CAP_AUTO_AVOID != 0 {
		line = append(line, "Av:"...)
		line = append(line, AvoidName(st.Avoid.Phase)...)
		line = append(line, " P:"...)
		line = AppendBit(line, p.PS2.OK)
		line = append(line, " I:"...)
		line = AppendBit(line, in.IMUOK)
		line = append(line, " Lk:"...)
		line = AppendBit(line, st.Mode == control.MODE_OFFBOARD)
	} else {
		line = append(line, "PS2:"...)
		line = AppendBit(line, p.PS2.OK)
		line = append(line, " Link:"...)
		line = AppendBit(line, st.Mode == control.MODE_OFFBOARD)
		line = append(line, " FS:"...)
		line = AppendBit(line, st.Failsafe)
	}
	d.ShowLineBytes(startRow+1, line)

	line = buf[:0]
	line = append(line, spec.Version...)
	line = append(line, ' ')
	line = append(line, ReasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = AppendBit(line, st.Speed.Enabled())
	d.ShowLineBytes(startRow+2, line)
}

//go:noinline
func drawStandardOLED(caps control.Caps, d *oled.Device, st *control.State, spec *AppSpec, p *Peripherals) {
	d.Clear()
	var buf [64]byte

	drawOLEDHeader(caps, d, &buf, st, spec, p)

	line := buf[:0]
	line = append(line, "Lv:"...)
	line = textfmt.AppendItoa(line, int(st.Level))
	line = append(line, " T:"...)
	line = AppendLine(line, p.LastInputs.Line)
	d.ShowLineBytes(3, line)

	line = buf[:0]
	if caps&control.CAP_AUTO_AVOID != 0 {
		line = append(line, "E:"...)
	} else {
		line = append(line, "Trk:"...)
	}
	line = textfmt.AppendItoa(line, int(st.Line.LastError))
	line = append(line, " A:"...)
	line = AppendBit(line, st.Line.Active)
	d.ShowLineBytes(4, line)

	drawOLEDStatus(caps, d, &buf, 5, st, spec, p)
}

//go:noinline
func drawGimbalOLED(caps control.Caps, d *oled.Device, st *control.State, spec *AppSpec, p *Peripherals) {
	d.Clear()
	var buf [64]byte

	drawOLEDHeader(caps, d, &buf, st, spec, p)

	line := buf[:0]
	line = append(line, "Pit:"...)
	if p.gimbalPitchPulse {
		line = textfmt.AppendItoa(line, int(p.gimbalPitchPulseNs/1000))
		line = append(line, "us"...)
	} else {
		line = textfmt.AppendItoa(line, st.Gimbal.CurPitch)
	}
	line = append(line, " Obs:"...)
	line = AppendBit(line, p.LastFrame.Flags&control.FLAG_OBSTACLE != 0)
	d.ShowLineBytes(3, line)

	drawOLEDStatus(caps, d, &buf, 4, st, spec, p)

	line = buf[:0]
	line = append(line, "Yaw:"...)
	line = textfmt.AppendItoa(line, st.Gimbal.CurYaw)
	line = append(line, " Son:"...)
	line = textfmt.AppendItoa(line, int(p.SonarSrv.LastAngle))
	d.ShowLineBytes(7, line)
}
