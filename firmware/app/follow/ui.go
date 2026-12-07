//go:build tinygo

// ui.go 把主循环快照画成 OLED 的 8 行；格式化辅助复用 apprun。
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
	line = append(line, "Follow "...)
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
	line = textfmt.AppendItoa(line, int(encTrk.CPSL))
	line = append(line, " R:"...)
	line = textfmt.AppendItoa(line, int(encTrk.CPSR))
	d.ShowLineBytes(4, line)

	line = buf[:0]
	line = append(line, "PS2:"...)
	line = apprun.AppendBit(line, ps2Rdr.OK)
	line = append(line, " Link:"...)
	line = apprun.AppendBit(line, st.Mode == control.MODE_OFFBOARD)
	line = append(line, " FS:"...)
	line = apprun.AppendBit(line, st.Failsafe)
	d.ShowLineBytes(5, line)

	line = buf[:0]
	line = append(line, FIRMWARE_VERSION...)
	line = append(line, ' ')
	line = append(line, apprun.ReasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = apprun.AppendBit(line, st.Speed.Enabled())
	d.ShowLineBytes(6, line)

	line = buf[:0]
	line = append(line, "Yaw:"...)
	line = textfmt.AppendItoa(line, gimbal.CurYaw)
	line = append(line, " Son:"...)
	line = textfmt.AppendItoa(line, int(lastSonarAngle))
	d.ShowLineBytes(7, line)
}
