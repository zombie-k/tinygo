// Package apprun 提供四套固件入口（akeman/arcade-enc/arcade-tt/follow）共享的薄运行时：
// 10ms 截止时间网格、UART 收发、PS2 快读/慢恢复、编码器采样、超声三点中值滤波、
// OLED DMA 看门狗调度、24B 遥测编码及 OLED 零分配行格式化辅助函数。
//
// 纯逻辑文件（ui.go、sonar_filter.go）不依赖 machine/tinygo，可直接主机 go test；
// 硬件相关编排放在 runtime.go（//go:build tinygo）。
package apprun

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// AppendBit 追加 '1'/'0'，零堆分配。
func AppendBit(dst []byte, v bool) []byte {
	if v {
		return append(dst, '1')
	}
	return append(dst, '0')
}

// AppendDistance 追加声呐距离（mm）；回波超出有效窗或无效时显示 "--"。
func AppendDistance(dst []byte, in control.Inputs) []byte {
	if !in.SonarValid || in.SonarMM < 0 {
		return append(dst, '-', '-')
	}
	return textfmt.AppendItoa(dst, int(in.SonarMM))
}

// AppendLine 按左到右顺序追加五路循迹逻辑状态。
func AppendLine(dst []byte, pins [5]bool) []byte {
	for _, on := range pins {
		dst = AppendBit(dst, on)
	}
	return dst
}

// ModeName 返回模式的简短 OLED 标签，未知模式显示 "?"。
func ModeName(m control.Mode) string {
	switch m {
	case control.MODE_RC:
		return "RC"
	case control.MODE_AUTO_LINE:
		return "LINE"
	case control.MODE_AUTO_AVOID:
		return "AVOID"
	case control.MODE_OFFBOARD:
		return "OFFB"
	default:
		return "?"
	}
}

// ArmedName 返回武装状态的显示文本。
func ArmedName(armed bool) string {
	if armed {
		return "ARMED"
	}
	return "DISARMED"
}

// AvoidName 把避障 FSM 相位缩成 4 字符内。
func AvoidName(p control.AvoidPhase) string {
	switch p {
	case control.AVOID_IDLE:
		return "Idle"
	case control.AVOID_STOPPING:
		return "Stop"
	case control.AVOID_SCAN_SET:
		return "Set"
	case control.AVOID_SCAN_SETTLE:
		return "Stl"
	case control.AVOID_SCAN_SAMPLE:
		return "Smp"
	case control.AVOID_CHOOSE:
		return "Cho"
	case control.AVOID_TURN:
		return "Turn"
	case control.AVOID_COOLDOWN:
		return "Cool"
	default:
		return "?"
	}
}

// ReasonName 把锁存的停车原因缩成 OLED 可显示的短名。
func ReasonName(r control.FailsafeReason) string {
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

// ClampInt16 把 int32 饱和夹紧到 int16，防止遥测字段回绕。
func ClampInt16(v int32) int16 {
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
}

// WrapYawCenti 将累计偏航角（0.01°）环绕映射到 [-18000, +18000)，
// 避免旋转超过 327.67° 后 int16 遥测字段永久饱和锁死。
func WrapYawCenti(v int32) int16 {
	const full = 36000
	m := v % full
	if m >= 18000 {
		m -= full
	} else if m < -18000 {
		m += full
	}
	return int16(m)
}

// CountsPerSec 把单个采样周期（periodMs）的编码器增量换算成 counts/s 并饱和到 int16。
func CountsPerSec(delta, periodMs int32) int16 {
	if periodMs <= 0 {
		return 0
	}
	return ClampInt16(delta * 1000 / periodMs)
}
