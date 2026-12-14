// Package demo 是 firmware/examples 共用的最小串口调试辅助。
//
// 它只配置 UART1（115200 8N1，PA9/PA10）并提供固定缓冲的文本输出，
// 避免示例为了打印几行日志引入 fmt/strconv。示例不是生产入口，但仍
// 遵守“热路径不分配、串口只由一个 goroutine 写”的基本约束。
package demo

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// UART 是示例统一使用的 UART1（与两车固件相同，方便接同一套上位机/串口）。
var UART = machine.UART1

// InitUART 配置 UART1 115200 8N1。示例在 main 开头调用一次。
func InitUART() {
	UART.Configure(machine.UARTConfig{BaudRate: 115200})
}

// SleepMS 睡 ms 毫秒，避免示例到处写 time.Duration 转换。
func SleepMS(ms int) {
	time.Sleep(time.Duration(ms) * time.Millisecond)
}

// WriteLine 输出一行纯文本（自动补 \r\n）。
func WriteLine(text string) {
	UART.Write([]byte(text))
	UART.Write([]byte("\r\n"))
}

// WriteKV 输出 "label=value\r\n"；value 用 textfmt.AppendItoa 写入
// 96 字节栈缓冲，不依赖 fmt/strconv。
func WriteKV(label string, value int) {
	var buf [96]byte
	line := buf[:0]
	line = append(line, label...)
	line = append(line, '=')
	line = textfmt.AppendItoa(line, value)
	line = append(line, '\r', '\n')
	UART.Write(line)
}

// WriteBits 输出 "label=10101\r\n"；true 显示 1、false 显示 0。
// 用于五路循迹/IR 等位状态，不解析极性。
func WriteBits(label string, bits []bool) {
	var buf [96]byte
	line := buf[:0]
	line = append(line, label...)
	line = append(line, '=')
	for _, on := range bits {
		if on {
			line = append(line, '1')
		} else {
			line = append(line, '0')
		}
	}
	line = append(line, '\r', '\n')
	UART.Write(line)
}

// Abs32 返回 int32 绝对值。
func Abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}
