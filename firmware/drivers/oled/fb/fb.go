// Package fb 是纯 Go 的 128x64 单色显存，布局与 SSD1306 GDDRAM 一致：
// 8 页、每页 128 字节，字节下标 page*128+x，位 y&7（bit0 是该页最上面的像素）。
//
// 本包不依赖 machine、time 或内存分配，因此可在主机上直接单元测试。
// oled 包持有一个 Buffer，并按页把 dirty 的页面刷到 I²C 显示屏。
// 单位：坐标 x∈[0,127]、y∈[0,63]，页号 row∈[0,7]，每页 8 个像素高。
package fb

// WIDTH、HEIGHT、PAGES、BUF_LEN 描述屏幕尺寸与显存大小：128x64 像素、
// 8 页、1024 字节（每页 128 字节，每字节竖排 8 个像素）。
const (
	WIDTH   = 128
	HEIGHT  = 64
	PAGES   = HEIGHT / 8 // 8
	BUF_LEN = WIDTH * PAGES
)

// Buffer 是一整屏图像，外加每页一个 dirty 标志。
type Buffer struct {
	pix   [BUF_LEN]byte // 1024 字节显存
	dirty [PAGES]bool
}

// Clear 清空图像并把所有页标脏：把可见像素擦掉也是对屏幕的一次修改，
// 必须让显示端收到。
func (b *Buffer) Clear() {
	for i := range b.pix {
		b.pix[i] = 0
	}
	b.MarkAllDirty()
}

// SetPixel 打开或关闭一个像素，越界坐标直接裁剪。
// 只有字节内容真的变化时才把该页标脏，避免无意义的 I²C 刷新。
func (b *Buffer) SetPixel(x, y int16, on bool) {
	if x < 0 || x >= WIDTH || y < 0 || y >= HEIGHT {
		return
	}
	// 页内布局：页号 = y/8，页内位 = y%8（bit0 在最上）。
	page := int(y >> 3)
	i := page*WIDTH + int(x)
	mask := byte(1) << uint(y&7)
	if on {
		if b.pix[i]&mask != 0 {
			return // 已经是亮的，不算变化
		}
		b.pix[i] |= mask
	} else {
		if b.pix[i]&mask == 0 {
			return // 已经是灭的，不算变化
		}
		b.pix[i] &^= mask
	}
	b.dirty[page] = true
}

// ShowLine 在第 row 页（0..7，每页 8 像素高）上绘制文本，使用内置 5x7 字体、
// 6 像素步进（5 列字形 + 1 列间隔）。显示宽度之外按像素裁剪：行尾字符可能
// 只画出左侧若干列，再往后的字符整体跳过；行号越界则什么都不画，字符超出
// 32..126 时画成 '?'。本函数不先清行：调用方按自己的节奏整屏重绘。
//
// 它转调 ShowLineBytes；string 到 []byte 的转换可能分配内存，所以固件热路径
// 应预先构造 []byte 并直接调用 ShowLineBytes。
func (b *Buffer) ShowLine(row int, text string) {
	b.ShowLineBytes(row, []byte(text))
}

// ShowLineBytes 是 ShowLine 的字节切片版本。调用方切片已存在时完全不分配
// 内存，适合周期性的 UI 重绘。
func (b *Buffer) ShowLineBytes(row int, text []byte) {
	if row < 0 || row >= PAGES {
		return
	}
	top := int16(row * 8)
	x := 0
	for i := 0; i < len(text); i++ {
		if x >= WIDTH {
			return // 行满，截断剩余字符
		}
		ch := text[i]
		if ch < 32 || ch > 126 {
			ch = '?'
		}
		g := &font5x7[ch-32]
		for col := 0; col < 5; col++ {
			line := g[col]
			for r := int16(0); r < 7; r++ {
				// 字模每列的 bit0 对应最上面一行，与 SetPixel 的页内布局一致。
				b.SetPixel(int16(x+col), top+r, line>>uint(r)&1 != 0)
			}
		}
		x += 6 // 5 列字形 + 1 列字符间隔
	}
}

// MarkAllDirty 把全部页标记为待刷新。
func (b *Buffer) MarkAllDirty() {
	for page := range b.dirty {
		b.dirty[page] = true
	}
}

// Page 返回第 page 页（0..7）的 128 字节切片，直接指向显存，不分配内存。
// 页号越界返回 nil。该切片是视图，调用方不得修改。
func (b *Buffer) Page(page int) []byte {
	if page < 0 || page >= PAGES {
		return nil
	}
	return b.pix[page*WIDTH : (page+1)*WIDTH]
}

// Bytes 返回完整 1024 字节显存的只读视图，按页连续排列（page*128+x）。
// 供整帧 DMA/阻塞刷新直接拷贝；调用方不得修改。返回切片不分配内存。
func (b *Buffer) Bytes() []byte {
	return b.pix[:]
}

// Dirty 报告该页自上次成功刷新后是否发生过变化。页号越界返回 false。
func (b *Buffer) Dirty(page int) bool {
	if page < 0 || page >= PAGES {
		return false
	}
	return b.dirty[page]
}

// ClearDirty 记录该页已经成功刷新到显示屏。页号越界时为空操作。
func (b *Buffer) ClearDirty(page int) {
	if page < 0 || page >= PAGES {
		return
	}
	b.dirty[page] = false
}
