package display

import (
	"image/color"
)

// Display 显示接口
type Display interface {
	// 基本操作
	Clear()
	Display() error
	SetPixel(x, y int16, c color.Color)

	// 缓冲区操作
	Buffer() []byte
	SwapBuffers() bool
	Flush() error

	// 图形绘制
	DrawChar(x, y int16, ch byte) error
	DrawText(x, y int16, text string) error
	DrawLine(x0, y0, x1, y1 int16, c color.Color)
	DrawRect(x, y, w, h int16, c color.Color, fill bool)
	DrawCircle(x, y, r int16, c color.Color, fill bool)

	// 获取信息
	Size() (width, height int16)
	Bounds() (x0, y0, x1, y1 int16)

	// 控制
	SetContrast(contrast uint8)
	Invert(invert bool)
	PowerOn()
	PowerOff()
}
