// Package fb is a pure 128x64 monochrome framebuffer laid out like SSD1306
// GDDRAM: 8 pages of 128 bytes, byte index page*128+x, bit y&7 (bit 0 is the
// top pixel of the page).
//
// It has no machine, time or allocation dependencies so it can be unit tested
// on the host. The oled package owns a Buffer and flushes dirty pages to an
// I2C display one page at a time.
package fb

const (
	Width  = 128
	Height = 64
	Pages  = Height / 8 // 8
	BufLen = Width * Pages
)

// Buffer is one full-screen image plus a per-page dirty flag.
type Buffer struct {
	pix   [BufLen]byte
	dirty [Pages]bool
}

// Clear blanks the image and marks every page dirty: blanking visible pixels
// is a change that the display still has to receive.
func (b *Buffer) Clear() {
	for i := range b.pix {
		b.pix[i] = 0
	}
	b.MarkAllDirty()
}

// SetPixel turns one pixel on or off, clipping coordinates outside the
// screen. A page is marked dirty only when the byte actually changes.
func (b *Buffer) SetPixel(x, y int16, on bool) {
	if x < 0 || x >= Width || y < 0 || y >= Height {
		return
	}
	page := int(y >> 3)
	i := page*Width + int(x)
	mask := byte(1) << uint(y&7)
	if on {
		if b.pix[i]&mask != 0 {
			return
		}
		b.pix[i] |= mask
	} else {
		if b.pix[i]&mask == 0 {
			return
		}
		b.pix[i] &^= mask
	}
	b.dirty[page] = true
}

// ShowLine draws text on one of the 8 pages (row 0..7, 8 pixels tall) using
// the built-in 5x7 font with a 6-pixel advance. Text wider than the screen is
// truncated; out-of-range rows and characters are ignored or drawn as '?'.
// The row is not cleared first: callers redraw the whole screen on their own
// schedule.
//
// It delegates to ShowLineBytes; the string-to-slice conversion may allocate,
// so firmware hot paths build into a []byte and call ShowLineBytes directly.
func (b *Buffer) ShowLine(row int, text string) {
	b.ShowLineBytes(row, []byte(text))
}

// ShowLineBytes is ShowLine over a caller-owned byte slice. It performs no
// allocation when the caller's slice already exists, which makes it safe for
// the periodic UI redraw.
func (b *Buffer) ShowLineBytes(row int, text []byte) {
	if row < 0 || row >= Pages {
		return
	}
	top := int16(row * 8)
	x := 0
	for i := 0; i < len(text); i++ {
		if x >= Width {
			return
		}
		ch := text[i]
		if ch < 32 || ch > 126 {
			ch = '?'
		}
		g := &font5x7[ch-32]
		for col := 0; col < 5; col++ {
			line := g[col]
			for r := int16(0); r < 7; r++ {
				b.SetPixel(int16(x+col), top+r, line>>uint(r)&1 != 0)
			}
		}
		x += 6 // 5 pixel glyph + 1 column gap
	}
}

// MarkAllDirty flags every page for flushing.
func (b *Buffer) MarkAllDirty() {
	for page := range b.dirty {
		b.dirty[page] = true
	}
}

// Page returns the 128-byte slice of page (0..7) backed by the framebuffer,
// without allocating. It returns nil for an out-of-range page. The slice is a
// view: callers must not modify it.
func (b *Buffer) Page(page int) []byte {
	if page < 0 || page >= Pages {
		return nil
	}
	return b.pix[page*Width : (page+1)*Width]
}

// Dirty reports whether page has changed since it was last flushed.
func (b *Buffer) Dirty(page int) bool {
	if page < 0 || page >= Pages {
		return false
	}
	return b.dirty[page]
}

// ClearDirty records that page has been flushed to the display.
func (b *Buffer) ClearDirty(page int) {
	if page < 0 || page >= Pages {
		return
	}
	b.dirty[page] = false
}
