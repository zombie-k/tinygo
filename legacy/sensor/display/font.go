package display

import _ "embed"

// 预编译的5x7字体（放在Flash中，减少RAM占用）
//
//go:embed font5x7.bin
var fontData []byte

// 绘制字符（直接写缓冲区）
func (o *OLED) DrawChar(x, y int16, ch byte) {
	if ch < 32 || ch > 126 || x >= o.width-5 || y >= o.height-7 {
		return
	}

	// 获取字体数据
	fontOffset := int(ch-32) * 5
	if fontOffset+5 > len(fontData) {
		return
	}

	// 直接操作缓冲区
	buf := o.Buffer()
	for dx := 0; dx < 5; dx++ {
		col := fontData[fontOffset+dx]
		colX := int(x) + dx
		for dy := 0; dy < 7; dy++ {
			if (col>>7)&1 == 1 {
				page := (int(y) + dy) / 8
				bit := uint8((int(y) + dy) % 8)
				idx := colX + page*128
				if idx < 1024 {
					(*buf)[idx] |= 1 << bit
				}
			}
		}
	}
}

// 绘制文本（批量操作）
func (o *OLED) DrawText(x, y int16, text string) {
	cx := int(x)
	cy := int(y)

	for _, ch := range text {
		if ch == '\n' {
			cy += 8
			cx = int(x)
		} else if ch == '\r' {
			cx = int(x)
		} else {
			if cx+5 < int(o.width) && cy+7 < int(o.height) {
				o.DrawChar(int16(cx), int16(cy), byte(ch))
			}
			cx += 6
		}
	}
}
