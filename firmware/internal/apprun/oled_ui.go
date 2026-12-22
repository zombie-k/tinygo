//go:build tinygo

package apprun

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// DrawOLED 统一渲染双车共享的 8 行 OLED 状态页（固定栈缓冲、零堆分配、单行 ≤21 字符）：
//
//	0: <Name> <Mode> <Armed>
//	1: D:<mm> IR:<L><R> Y:<yaw>
//	2: Thr:<thr> Trn:<trn>[ AK| AR]
//	3: Lv:<lv> T:<5bits> E:<err>
//	4: Gim P:<pitch> Y:<yaw> S:<sonar>
//	5: Enc L:<cpsL> R:<cpsR>
//	6: Av:<phase> P:<ps2> I:<imu> Lk:<offb>
//	7: <ver> <reason> CL:<0/1>
//
//go:noinline
func DrawOLED(caps control.Caps, d *oled.Device, st *control.State, spec *AppSpec, p *Peripherals) {
	d.Clear()
	in := p.LastInputs
	frame := p.LastFrame

	line := p.oledBuf[:0]
	line = append(line, spec.Name...)
	line = append(line, ' ')
	line = append(line, ModeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, ArmedName(st.Armed)...)
	d.ShowLineBytes(0, line)

	line = p.oledBuf[:0]
	line = append(line, "D:"...)
	line = AppendDistance(line, in)
	line = append(line, " IR:"...)
	line = AppendBit(line, in.IRLeft)
	line = AppendBit(line, in.IRRight)
	if caps&control.CAP_IMU != 0 {
		line = append(line, " Y:"...)
		line = textfmt.AppendItoa(line, int(in.YawCentiDeg/100))
	}
	d.ShowLineBytes(1, line)

	line = p.oledBuf[:0]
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

	line = p.oledBuf[:0]
	line = append(line, "Lv:"...)
	line = textfmt.AppendItoa(line, int(st.Level))
	if caps&control.CAP_LINE != 0 {
		line = append(line, " T:"...)
		line = AppendLine(line, in.Line)
		line = append(line, " E:"...)
		line = textfmt.AppendItoa(line, int(st.Line.LastError))
	}
	d.ShowLineBytes(3, line)

	line = p.oledBuf[:0]
	if caps&control.CAP_GIMBAL != 0 {
		line = append(line, "Gim P:"...)
		line = textfmt.AppendItoa(line, int(st.Gimbal.CurPitch))
		line = append(line, " Y:"...)
		line = textfmt.AppendItoa(line, int(st.Gimbal.CurYaw))
		line = append(line, " S:"...)
	} else {
		line = append(line, "Son:"...)
	}
	line = textfmt.AppendItoa(line, int(p.SonarSrv.LastAngle))
	d.ShowLineBytes(4, line)

	line = p.oledBuf[:0]
	line = append(line, "Enc L:"...)
	if caps&control.CAP_ENCODERS != 0 {
		line = textfmt.AppendItoa(line, int(p.Enc.CPSL))
		line = append(line, " R:"...)
		line = textfmt.AppendItoa(line, int(p.Enc.CPSR))
	} else {
		line = append(line, "0 R:0"...)
	}
	d.ShowLineBytes(5, line)

	line = p.oledBuf[:0]
	line = append(line, "Av:"...)
	line = append(line, AvoidName(st.Avoid.Phase)...)
	line = append(line, " P:"...)
	line = AppendBit(line, p.PS2.OK)
	line = append(line, " I:"...)
	line = AppendBit(line, in.IMUOK)
	line = append(line, " Lk:"...)
	line = AppendBit(line, st.Mode == control.MODE_OFFBOARD)
	d.ShowLineBytes(6, line)

	line = p.oledBuf[:0]
	line = append(line, spec.Version...)
	line = append(line, ' ')
	line = append(line, ReasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = AppendBit(line, st.Speed.Enabled())
	d.ShowLineBytes(7, line)
}
