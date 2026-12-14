//go:build tinygo

package apprun

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// DrawOLEDHeader 绘制四车共用的 OLED 前 3 行（0: 车型/模式/武装，1: 距离/IR/可选偏航，2: 油门/转向），
// 复用调用方提供的 64B 缓冲，不引入额外分配。
func DrawOLEDHeader(d *oled.Device, buf *[64]byte, st *control.State, spec *AppSpec, p *Peripherals) {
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
	if !spec.Config.HasIMU {
		line = append(line, '/')
	}
	line = AppendBit(line, in.IRRight)
	if spec.Config.HasIMU {
		line = append(line, " Y:"...)
		line = textfmt.AppendItoa(line, int(in.YawCentiDeg/100))
	}
	d.ShowLineBytes(1, line)

	line = buf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendItoa(line, int(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	d.ShowLineBytes(2, line)
}

// DrawOLEDStatus 从 startRow 起绘制四车共用的 3 行状态区（编码器、链路/避障、版本/故障/闭环），
// 复用调用方提供的 64B 缓冲，不引入额外分配。
func DrawOLEDStatus(d *oled.Device, buf *[64]byte, startRow int, st *control.State, spec *AppSpec, p *Peripherals) {
	in := p.LastInputs

	line := buf[:0]
	line = append(line, "Enc L:"...)
	if spec.Config.HasEncoders {
		line = textfmt.AppendItoa(line, int(p.Enc.CPSL))
		line = append(line, " R:"...)
		line = textfmt.AppendItoa(line, int(p.Enc.CPSR))
	} else {
		line = append(line, "0 R:0"...)
	}
	d.ShowLineBytes(startRow, line)

	line = buf[:0]
	if spec.Config.AllowAuto {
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

// DrawStandardOLED 绘制通用 8 行调试界面（akeman / arcade / tt 共用）；
// 按车型能力位自动适配 IMU 偏航、避障阶段与编码器行。
//
//go:noinline
func DrawStandardOLED(d *oled.Device, st *control.State, spec *AppSpec, p *Peripherals) {
	d.Clear()
	var buf [64]byte

	DrawOLEDHeader(d, &buf, st, spec, p)

	line := buf[:0]
	line = append(line, "Lv:"...)
	line = textfmt.AppendItoa(line, int(st.Level))
	line = append(line, " T:"...)
	line = AppendLine(line, p.LastInputs.Line)
	d.ShowLineBytes(3, line)

	line = buf[:0]
	if spec.Config.AllowAuto {
		line = append(line, "E:"...)
	} else {
		line = append(line, "Trk:"...)
	}
	line = textfmt.AppendItoa(line, int(st.Line.LastError))
	line = append(line, " A:"...)
	line = AppendBit(line, st.Line.Active)
	d.ShowLineBytes(4, line)

	DrawOLEDStatus(d, &buf, 5, st, spec, p)
}
