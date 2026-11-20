package display

import (
	"errors"
	"image/color"
)

// DrawChar 绘制字符
func (d *SSD1306) DrawChar(x, y int16, ch byte) error {
	if font == nil {
		return errors.New("font not initialized")
	}

	charData := font.GetChar(ch)
	if charData == nil {
		return errors.New("invalid character")
	}

	buf := d.Buffer()

	for col := 0; col < 5; col++ {
		colData := charData[col]
		colX := int(x) + col

		for row := 0; row < 7; row++ {
			if (colData>>uint(row))&1 == 1 {
				page := (int(y) + row) / 8
				bit := uint8((int(y) + row) % 8)
				idx := colX + page*128

				if idx < len(buf) {
					buf[idx] |= 1 << bit
				}
			}
		}
	}

	return nil
}

// DrawText 绘制文本
func (d *SSD1306) DrawText(x, y int16, text string) error {
	cursorX := int(x)
	cursorY := int(y)

	for _, ch := range text {
		switch ch {
		case '\n':
			cursorY += font.LineSpacing()
			cursorX = int(x)
		case '\r':
			cursorX = int(x)
		case '\t':
			cursorX += font.CharWidth() * 4
		default:
			if cursorX+font.CharWidth() < int(d.width) && cursorY+font.CharHeight() < int(d.height) {
				d.DrawChar(int16(cursorX), int16(cursorY), byte(ch))
			}
			cursorX += font.CharWidth() + 1
		}
	}

	return nil
}

// DrawLine 绘制直线（Bresenham算法）
func (d *SSD1306) DrawLine(x0, y0, x1, y1 int16, c color.Color) {
	dx := abs(x1 - x0)
	dy := abs(y1 - y0)

	var sx, sy int16
	if x0 < x1 {
		sx = 1
	} else {
		sx = -1
	}

	if y0 < y1 {
		sy = 1
	} else {
		sy = -1
	}

	err := dx - dy

	for {
		d.SetPixel(x0, y0, c)

		if x0 == x1 && y0 == y1 {
			break
		}

		e2 := 2 * err
		if e2 > -dy {
			err -= dy
			x0 += sx
		}

		if e2 < dx {
			err += dx
			y0 += sy
		}
	}
}

// DrawRect 绘制矩形
func (d *SSD1306) DrawRect(x, y, w, h int16, c color.Color, fill bool) {
	if fill {
		for i := int16(0); i < h; i++ {
			for j := int16(0); j < w; j++ {
				d.SetPixel(x+j, y+i, c)
			}
		}
	} else {
		// 上边
		d.DrawLine(x, y, x+w-1, y, c)
		// 下边
		d.DrawLine(x, y+h-1, x+w-1, y+h-1, c)
		// 左边
		d.DrawLine(x, y, x, y+h-1, c)
		// 右边
		d.DrawLine(x+w-1, y, x+w-1, y+h-1, c)
	}
}

// DrawCircle 绘制圆形
func (d *SSD1306) DrawCircle(x, y, r int16, c color.Color, fill bool) {
	if fill {
		// 填充圆
		for i := -r; i <= r; i++ {
			for j := -r; j <= r; j++ {
				if i*i+j*j <= r*r {
					d.SetPixel(x+j, y+i, c)
				}
			}
		}
	} else {
		// 空心圆（Bresenham算法）
		f := 1 - r
		ddF_x := int16(0)
		ddF_y := -2 * r
		cx := int16(0)
		cy := r

		d.SetPixel(x, y+r, c)
		d.SetPixel(x, y-r, c)
		d.SetPixel(x+r, y, c)
		d.SetPixel(x-r, y, c)

		for cx < cy {
			if f >= 0 {
				cy--
				ddF_y += 2
				f += ddF_y
			}

			cx++
			ddF_x += 2
			f += ddF_x + 1

			d.SetPixel(x+cx, y+cy, c)
			d.SetPixel(x-cx, y+cy, c)
			d.SetPixel(x+cx, y-cy, c)
			d.SetPixel(x-cx, y-cy, c)
			d.SetPixel(x+cy, y+cx, c)
			d.SetPixel(x-cy, y+cx, c)
			d.SetPixel(x+cy, y-cx, c)
			d.SetPixel(x-cy, y-cx, c)
		}
	}
}

// abs 绝对值
func abs(x int16) int16 {
	if x < 0 {
		return -x
	}
	return x
}
