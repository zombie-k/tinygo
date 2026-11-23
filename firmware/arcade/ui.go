// ui.go 把主循环快照绘制成 OLED 的 8 行调试界面。Draw 只写显存，不碰 I2C；
// 整帧 DMA 刷新由 hardware.ServiceDisplay 调度。
// 行号 0..7 与 SSD1306 的 8 个 page 一一对应，每行最多 21 个 5x7 字符。
// 零分配：所有行复用同一个 [64]byte 栈缓冲，用 append 和 textfmt.AppendItoa
// 拼装，再交给 fb.ShowLineBytes；不使用 fmt/strconv/字符串拼接。
package main

import (
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// Draw 把 8 行调试界面画进 framebuffer。它不访问 I2C：ServiceDisplay 负责页
// 刷新。实时数据全部来自主循环维护的 hw 快照，因此可在同一循环内安全读取。
//
// 行布局（0 起）：
//
//	0 Arcade 模式 武装状态
//	1 声呐距离(mm) IR 左/右
//	2 油门 转向
//	3 速度档 五路循迹 T1..T5
//	4 循迹线误差 与“看到线”标志
//	5 左右编码器 counts/s
//	6 PS2 已配置 Link 故障锁存
//	7 固件版本 安全原因
func Draw(b *fb.Buffer, st *control.State) {
	b.Clear()

	// 复制快照；hw 为 nil 时（理论上仅测试）显示零值。
	var in control.Inputs
	var frame control.DriveFrame
	ps2Present := false
	var encL, encR int16
	if hw != nil {
		in = hw.lastInputs
		frame = hw.lastFrame
		ps2Present = hw.ps2Present
		encL, encR = hw.encL, hw.encR
	}

	// 唯一的行缓冲，反复以 buf[:0] 复用；容量足够 21 字符加余量。
	var buf [64]byte

	line := buf[:0]
	line = append(line, "Arcade "...)
	line = append(line, modeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, armedName(st.Armed)...)
	b.ShowLineBytes(0, line)

	// Arcade 没有 IR 探头，IR 两位恒为 0；保留布局便于与 AkeMan 对照。
	line = buf[:0]
	line = append(line, "D:"...)
	line = appendDistance(line, in)
	line = append(line, " IR:"...)
	line = appendBit(line, in.IRLeft)
	line = append(line, '/')
	line = appendBit(line, in.IRRight)
	b.ShowLineBytes(1, line)

	line = buf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendItoa(line, int(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	b.ShowLineBytes(2, line)

	line = buf[:0]
	line = append(line, "Lv:"...)
	line = textfmt.AppendItoa(line, int(st.Level))
	line = append(line, " T:"...)
	line = appendLine(line, in.Line)
	b.ShowLineBytes(3, line)

	// Trk 显示循迹器最近一次线误差 LastError（不是 PID 内部误差）；
	// A 表示本拍是否看到线。
	line = buf[:0]
	line = append(line, "Trk:"...)
	line = textfmt.AppendItoa(line, int(st.Line.LastError))
	line = append(line, " A:"...)
	line = appendBit(line, st.Line.Active)
	b.ShowLineBytes(4, line)

	line = buf[:0]
	line = append(line, "Enc L:"...)
	line = textfmt.AppendItoa(line, int(encL))
	line = append(line, " R:"...)
	line = textfmt.AppendItoa(line, int(encR))
	b.ShowLineBytes(5, line)

	// PS2 位显示接收机“已握手”（连续 3 个坏包才清除），FS 位是 failsafe 锁存。
	line = buf[:0]
	line = append(line, "PS2:"...)
	line = appendBit(line, ps2Present)
	line = append(line, " Link:"...)
	line = appendBit(line, st.Mode == control.ModeLink)
	line = append(line, " FS:"...)
	line = appendBit(line, st.Failsafe)
	b.ShowLineBytes(6, line)

	line = buf[:0]
	line = append(line, firmwareVersion...)
	line = append(line, ' ')
	line = append(line, reasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = appendBit(line, st.Speed.Enabled())
	b.ShowLineBytes(7, line)
}

// appendBit 追加 "1"/"0"，不分配内存。
func appendBit(dst []byte, v bool) []byte {
	if v {
		return append(dst, '1')
	}
	return append(dst, '0')
}

// appendDistance 追加声呐距离（mm）；回波超出有效窗时显示 "--"。
func appendDistance(dst []byte, in control.Inputs) []byte {
	if !in.SonarValid || in.SonarMM < 0 {
		return append(dst, '-', '-')
	}
	return textfmt.AppendItoa(dst, int(in.SonarMM))
}

// appendLine 按左到右顺序追加五路循迹逻辑状态。
func appendLine(dst []byte, pins [5]bool) []byte {
	for _, on := range pins {
		dst = appendBit(dst, on)
	}
	return dst
}

// modeName 返回模式的三/四字母缩写，未知模式显示 "?"。Arcade 不允许 Auto，
// 但显示函数仍保留该分支以便共用格式。
func modeName(m control.Mode) string {
	switch m {
	case control.ModeManual:
		return "MAN"
	case control.ModeTracker:
		return "TRK"
	case control.ModeAuto:
		return "AUTO"
	case control.ModeLink:
		return "LINK"
	default:
		return "?"
	}
}

// armedName 返回武装状态的显示文本。
func armedName(armed bool) string {
	if armed {
		return "ARMED"
	}
	return "DISARMED"
}

// reasonName 把锁存的停车原因缩成 OLED 可显示的短名。
func reasonName(r control.FailsafeReason) string {
	switch r {
	case control.FailsafeNone:
		return "None"
	case control.FailsafeDisarmed:
		return "Disarm"
	case control.FailsafePS2Lost:
		return "PS2Lost"
	case control.FailsafeLinkLost:
		return "LinkLost"
	case control.FailsafeModeChange:
		return "ModeChg"
	case control.FailsafeProtocol:
		return "Proto"
	case control.FailsafeStall:
		return "Stall"
	default:
		return "?"
	}
}
