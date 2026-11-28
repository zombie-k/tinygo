// ui.go 把主循环快照绘制成 OLED 的 8 行调试界面；格式化辅助复用 apprun。
package main

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func Draw(d *oled.Device, st *control.State) {
	d.Clear()

	in := lastInputs
	frame := lastFrame
	var buf [64]byte

	line := buf[:0]
	line = append(line, "AkeMan "...)
	line = append(line, apprun.ModeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, apprun.ArmedName(st.Armed)...)
	d.ShowLineBytes(0, line)

	line = buf[:0]
	line = append(line, "D:"...)
	line = apprun.AppendDistance(line, in)
	line = append(line, " IR:"...)
	line = apprun.AppendBit(line, in.IRLeft)
	line = apprun.AppendBit(line, in.IRRight)
	line = append(line, " Y:"...)
	line = textfmt.AppendItoa(line, int(in.YawCentiDeg/100))
	d.ShowLineBytes(1, line)

	line = buf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendItoa(line, int(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	d.ShowLineBytes(2, line)

	line = buf[:0]
	line = append(line, "Lv:"...)
	line = textfmt.AppendItoa(line, int(st.Level))
	line = append(line, " T:"...)
	line = apprun.AppendLine(line, in.Line)
	d.ShowLineBytes(3, line)

	line = buf[:0]
	line = append(line, "E:"...)
	line = textfmt.AppendItoa(line, int(st.Line.LastError))
	line = append(line, " Raw:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	d.ShowLineBytes(4, line)

	line = buf[:0]
	line = append(line, "Enc L:"...)
	line = textfmt.AppendItoa(line, int(encTrk.CPSL))
	line = append(line, " R:"...)
	line = textfmt.AppendItoa(line, int(encTrk.CPSR))
	d.ShowLineBytes(5, line)

	line = buf[:0]
	line = append(line, "Av:"...)
	line = append(line, apprun.AvoidName(st.Avoid.Phase)...)
	line = append(line, " P:"...)
	line = apprun.AppendBit(line, ps2Rdr.OK)
	line = append(line, " I:"...)
	line = apprun.AppendBit(line, in.IMUOK)
	line = append(line, " Lk:"...)
	line = apprun.AppendBit(line, st.Mode == control.MODE_LINK)
	d.ShowLineBytes(6, line)

	line = buf[:0]
	line = append(line, FIRMWARE_VERSION...)
	line = append(line, ' ')
	line = append(line, apprun.ReasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = apprun.AppendBit(line, st.Speed.Enabled())
	d.ShowLineBytes(7, line)
}
