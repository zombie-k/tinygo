//go:build tinygo

// ui.go 把主循环快照画成 OLED 的 8 行。Draw 只写显存，不碰 I2C；
// 整帧 DMA 由 ServiceDisplay 调度。每行最多 21 个 5x7 字符。
// 行缓冲放在栈上，不用 fmt。
package main

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// Draw 画跟随车这一屏。没有循迹。俯仰和障碍是这套固件自己的状态。
//
//	0 Follow 模式 武装
//	1 声呐 mm，红外左/右
//	2 油门 转向（已经过门控的这一拍）
//	3 俯仰角度 障碍
//	4 左右编码器 counts/s
//	5 PS2 已握手、是否 Link、故障锁存
//	6 版本 停车原因 速度环
//	7 水平锁中、超声舵机锁在正前
func Draw(d *oled.Device, st *control.State) {
	d.Clear()

	in := lastInputs
	frame := lastFrame
	var buf [64]byte

	line := buf[:0]
	line = append(line, "Follow "...)
	line = append(line, modeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, armedName(st.Armed)...)
	d.ShowLineBytes(0, line)

	line = buf[:0]
	line = append(line, "D:"...)
	line = appendDistance(line, in)
	line = append(line, " IR:"...)
	line = appendBit(line, in.IRLeft)
	line = append(line, '/')
	line = appendBit(line, in.IRRight)
	d.ShowLineBytes(1, line)

	line = buf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendItoa(line, int(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	d.ShowLineBytes(2, line)

	line = buf[:0]
	line = append(line, "Pit:"...)
	line = textfmt.AppendItoa(line, pitchAngle)
	line = append(line, " Obs:"...)
	line = appendBit(line, frame.Flags&control.FLAG_OBSTACLE != 0)
	d.ShowLineBytes(3, line)

	line = buf[:0]
	line = append(line, "Enc L:"...)
	line = textfmt.AppendItoa(line, int(encL))
	line = append(line, " R:"...)
	line = textfmt.AppendItoa(line, int(encR))
	d.ShowLineBytes(4, line)

	line = buf[:0]
	line = append(line, "PS2:"...)
	line = appendBit(line, ps2Present)
	line = append(line, " Link:"...)
	line = appendBit(line, st.Mode == control.MODE_LINK)
	line = append(line, " FS:"...)
	line = appendBit(line, st.Failsafe)
	d.ShowLineBytes(5, line)

	line = buf[:0]
	line = append(line, FIRMWARE_VERSION...)
	line = append(line, ' ')
	line = append(line, reasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = appendBit(line, st.Speed.Enabled())
	d.ShowLineBytes(6, line)

	line = buf[:0]
	line = append(line, "Yaw:mid Son:90"...)
	d.ShowLineBytes(7, line)
}

func appendBit(dst []byte, v bool) []byte {
	if v {
		return append(dst, '1')
	}
	return append(dst, '0')
}

func appendDistance(dst []byte, in control.Inputs) []byte {
	if !in.SonarValid || in.SonarMM < 0 {
		return append(dst, '-', '-')
	}
	return textfmt.AppendItoa(dst, int(in.SonarMM))
}

func modeName(m control.Mode) string {
	switch m {
	case control.MODE_MANUAL:
		return "MAN"
	case control.MODE_LINE:
		return "TRK"
	case control.MODE_AUTO:
		return "AUTO"
	case control.MODE_LINK:
		return "LINK"
	default:
		return "?"
	}
}

func armedName(armed bool) string {
	if armed {
		return "ARMED"
	}
	return "DISARMED"
}

func reasonName(r control.FailsafeReason) string {
	switch r {
	case control.FAILSAFE_NONE:
		return "None"
	case control.FAILSAFE_DISARMED:
		return "Disarm"
	case control.FAILSAFE_PS2_LOST:
		return "PS2Lost"
	case control.FAILSAFE_LINK_LOST:
		return "LinkLost"
	case control.FAILSAFE_MODE_CHANGE:
		return "ModeChg"
	case control.FAILSAFE_PROTOCOL:
		return "Proto"
	case control.FAILSAFE_STALL:
		return "Stall"
	default:
		return "?"
	}
}
