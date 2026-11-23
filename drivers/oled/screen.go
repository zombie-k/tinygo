// Package oled 提供 128×64 OLED 的屏幕接口与 SSD1306 实现。
//
// 对外 API 保持简单：Clear/ClearLine/ShowText/ShowLine/Flush/Display/Size。
// SSD1306 实现使用 1024 字节显存 + 双缓冲，Flush 优先走 DMA，失败/关闭时
// 回退阻塞 I2C。
package oled

const (
	Width      = 128
	Height     = 64
	Rows       = 8
	LineHeight = 8
	// DefaultCols 是按 6×8 字体估算的一行字符数，用于 Fit 裁剪。
	DefaultCols = 21
)

// Screen 是 OLED 显示接口。
type Screen interface {
	Clear()
	ClearLine(row int)
	ShowText(x, y int16, text string)
	ShowLine(row int, text string)
	Flush() bool
	Display() // 兼容旧 API：等价于 Flush
	Wait()    // 等待 DMA/阻塞传输结束
	Size() (int16, int16)
}

// LineY 返回第 row 行文字的字体基线 y 坐标（行高 8px）。
func LineY(row int) int16 {
	if row < 0 {
		row = 0
	}
	if row >= Rows {
		row = Rows - 1
	}
	return int16(row*LineHeight + 7)
}

// Fit 按字符数裁剪文本，避免超出一行（SSD1306 硬件仍会裁剪像素）。
func Fit(text string, maxCols int) string {
	if maxCols <= 0 {
		return ""
	}
	runes := []rune(text)
	if len(runes) <= maxCols {
		return text
	}
	return string(runes[:maxCols])
}
