package fb_test

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
)

// TestPageLayout 锁定 GDDRAM 布局：字节下标 page*128+x，位 y&7。
func TestPageLayout(t *testing.T) {
	var b fb.Buffer
	b.SetPixel(0, 0, true)
	b.SetPixel(127, 63, true)
	if b.Page(0)[0] != 0x01 {
		t.Fatalf("p0=%02X", b.Page(0)[0])
	}
	if b.Page(7)[127] != 0x80 {
		t.Fatalf("p7=%02X", b.Page(7)[127])
	}
	if !b.Dirty(0) || !b.Dirty(7) {
		t.Fatal("dirty")
	}
	b.ClearDirty(0)
	if b.Dirty(0) {
		t.Fatal("clear dirty")
	}
}

// TestPageSlices 验证常量取值，并确认 Page 返回的是显存视图而非拷贝。
func TestPageSlices(t *testing.T) {
	var b fb.Buffer
	if fb.Width != 128 || fb.Height != 64 || fb.Pages != 8 || fb.BufLen != 1024 {
		t.Fatalf("constants: %d %d %d %d", fb.Width, fb.Height, fb.Pages, fb.BufLen)
	}
	for page := 0; page < fb.Pages; page++ {
		if got := len(b.Page(page)); got != fb.Width {
			t.Fatalf("page %d len=%d", page, got)
		}
	}
	// 直接改 Page 的返回值应能反映到下一次 Page 读取（别名关系）。
	b.Page(3)[0] = 0xFF
	if b.Page(3)[0] != 0xFF {
		t.Fatal("Page does not alias the buffer")
	}
	if b.Page(-1) != nil || b.Page(fb.Pages) != nil {
		t.Fatal("out-of-range page should be nil")
	}
}

var pageSink []byte

// TestPageNoAlloc 守住"Page 是缓冲内视图"的契约：调用不得分配内存。
func TestPageNoAlloc(t *testing.T) {
	var b fb.Buffer
	if n := testing.AllocsPerRun(100, func() { pageSink = b.Page(3) }); n != 0 {
		t.Fatalf("Page allocated %v times per run", n)
	}
}

// TestSetPixelClips 验证四个方向的越界坐标都被忽略，既不写显存也不标脏。
func TestSetPixelClips(t *testing.T) {
	var b fb.Buffer
	b.SetPixel(-1, 0, true)
	b.SetPixel(0, -1, true)
	b.SetPixel(128, 0, true)
	b.SetPixel(0, 64, true)
	for page := 0; page < fb.Pages; page++ {
		if b.Dirty(page) {
			t.Fatalf("page %d dirty after clipped writes", page)
		}
		for i, v := range b.Page(page) {
			if v != 0 {
				t.Fatalf("page %d[%d]=%02X", page, i, v)
			}
		}
	}
}

// TestSetPixelOff 验证关灯会真的清位并标脏，而重复关灯是无变化操作。
func TestSetPixelOff(t *testing.T) {
	var b fb.Buffer
	b.SetPixel(5, 5, true)
	b.ClearDirty(0)
	b.SetPixel(5, 5, false)
	if b.Page(0)[5] != 0 {
		t.Fatalf("p0[5]=%02X", b.Page(0)[5])
	}
	if !b.Dirty(0) {
		t.Fatal("clearing a lit pixel must mark the page dirty")
	}
	b.ClearDirty(0)
	b.SetPixel(5, 5, false) // 已经是灭的：无变化，不应标脏
	if b.Dirty(0) {
		t.Fatal("no-op write marked the page dirty")
	}
}

// TestShowLineGlyph 验证字形方向：5 列、6 像素步进，字模 bit0 是页内最上面
// 一行。
func TestShowLineGlyph(t *testing.T) {
	var b fb.Buffer
	b.ShowLine(1, "A")
	want := [5]byte{0x7E, 0x11, 0x11, 0x11, 0x7E} // font5x7 的 'A'
	for col, w := range want {
		if got := b.Page(1)[col]; got != w {
			t.Fatalf("col %d = %02X, want %02X", col, got, w)
		}
	}
	// 第 5 列是字符间隔，应保持空白，说明步进为 6。
	for _, v := range b.Page(1)[5:] {
		if v != 0 {
			t.Fatalf("unexpected pixels beyond glyph: %02X", v)
		}
	}
	if !b.Dirty(1) {
		t.Fatal("row not dirty")
	}
}

// TestShowLineClips 验证超宽文本被截断，不会越界写显存。
func TestShowLineClips(t *testing.T) {
	var b fb.Buffer
	b.ShowLine(0, "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789")
	if len(b.Page(0)) != 128 {
		t.Fatalf("len=%d", len(b.Page(0)))
	}
}

// TestShowLineBytesMatchesShowLine 验证字节切片入口与字符串入口绘制结果完全一致。
func TestShowLineBytesMatchesShowLine(t *testing.T) {
	var want, got fb.Buffer
	text := "Lv:90 T:10101 ~ok"
	want.ShowLine(4, text)
	got.ShowLineBytes(4, []byte(text))
	for page := 0; page < fb.Pages; page++ {
		for i := range want.Page(page) {
			if want.Page(page)[i] != got.Page(page)[i] {
				t.Fatalf("page %d byte %d differs: %02X vs %02X",
					page, i, want.Page(page)[i], got.Page(page)[i])
			}
		}
	}
}

// TestShowLineBytesNoAlloc 守住 UI 热路径：绘制已准备好的行必须零分配。
func TestShowLineBytesNoAlloc(t *testing.T) {
	var b fb.Buffer
	text := []byte("Enc L:1234 R:-5678")
	if n := testing.AllocsPerRun(100, func() {
		b.ShowLineBytes(5, text)
	}); n != 0 {
		t.Fatalf("ShowLineBytes allocated %v times per run", n)
	}
}

// TestShowLineRowBounds 验证越界行号被忽略，不产生任何 dirty。
func TestShowLineRowBounds(t *testing.T) {
	var b fb.Buffer
	b.ShowLine(-1, "A")
	b.ShowLine(fb.Pages, "A")
	for page := 0; page < fb.Pages; page++ {
		if b.Dirty(page) {
			t.Fatalf("page %d dirty after out-of-range ShowLine", page)
		}
	}
}

// TestClear 验证清屏把 1024 字节全部归零，并把所有页标脏以便刷到屏幕。
func TestClear(t *testing.T) {
	var b fb.Buffer
	b.SetPixel(0, 0, true)
	b.SetPixel(127, 63, true)
	b.Clear()
	for page := 0; page < fb.Pages; page++ {
		if !b.Dirty(page) {
			t.Fatalf("page %d not dirty after Clear", page)
		}
		for i, v := range b.Page(page) {
			if v != 0 {
				t.Fatalf("page %d[%d]=%02X", page, i, v)
			}
		}
	}
}

// TestMarkAllDirty 验证批量标脏、逐页清脏，以及越界页的 Dirty 查询。
func TestMarkAllDirty(t *testing.T) {
	var b fb.Buffer
	b.MarkAllDirty()
	for page := 0; page < fb.Pages; page++ {
		if !b.Dirty(page) {
			t.Fatalf("page %d not dirty", page)
		}
		b.ClearDirty(page)
	}
	if b.Dirty(0) {
		t.Fatal("ClearDirty failed")
	}
	if b.Dirty(-1) || b.Dirty(fb.Pages) {
		t.Fatal("out-of-range page reports dirty")
	}
}
