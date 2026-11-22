package fb_test

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
)

// TestPageLayout pins the GDDRAM layout: index page*128+x, bit y&7.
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

// TestPageSlices checks the constants and that Page returns a view, not a copy.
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
	b.Page(3)[0] = 0xFF
	if b.Page(3)[0] != 0xFF {
		t.Fatal("Page does not alias the buffer")
	}
	if b.Page(-1) != nil || b.Page(fb.Pages) != nil {
		t.Fatal("out-of-range page should be nil")
	}
}

var pageSink []byte

// TestPageNoAlloc guards the contract that Page is an in-buffer view.
func TestPageNoAlloc(t *testing.T) {
	var b fb.Buffer
	if n := testing.AllocsPerRun(100, func() { pageSink = b.Page(3) }); n != 0 {
		t.Fatalf("Page allocated %v times per run", n)
	}
}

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
	b.SetPixel(5, 5, false) // already off: no change, no dirty
	if b.Dirty(0) {
		t.Fatal("no-op write marked the page dirty")
	}
}

// TestShowLineGlyph checks glyph orientation: 5 columns at 6px pitch, LSB is
// the top row of the page.
func TestShowLineGlyph(t *testing.T) {
	var b fb.Buffer
	b.ShowLine(1, "A")
	want := [5]byte{0x7E, 0x11, 0x11, 0x11, 0x7E} // font5x7 'A'
	for col, w := range want {
		if got := b.Page(1)[col]; got != w {
			t.Fatalf("col %d = %02X, want %02X", col, got, w)
		}
	}
	for _, v := range b.Page(1)[5:] {
		if v != 0 {
			t.Fatalf("unexpected pixels beyond glyph: %02X", v)
		}
	}
	if !b.Dirty(1) {
		t.Fatal("row not dirty")
	}
}

func TestShowLineClips(t *testing.T) {
	var b fb.Buffer
	b.ShowLine(0, "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789")
	if len(b.Page(0)) != 128 {
		t.Fatalf("len=%d", len(b.Page(0)))
	}
}

// TestShowLineBytesMatchesShowLine checks that the byte-slice entry point
// paints exactly what the string entry point does.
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

// TestShowLineBytesNoAlloc guards the UI hot path: drawing a prepared line
// must not allocate.
func TestShowLineBytesNoAlloc(t *testing.T) {
	var b fb.Buffer
	text := []byte("Enc L:1234 R:-5678")
	if n := testing.AllocsPerRun(100, func() {
		b.ShowLineBytes(5, text)
	}); n != 0 {
		t.Fatalf("ShowLineBytes allocated %v times per run", n)
	}
}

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
