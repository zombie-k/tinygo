package oled

import (
	"bytes"
	"errors"
	"testing"
)

// fakeI2C records every transaction and can fail one chosen call. failAt is
// the zero-based call index to reject; -1 never fails.
type fakeI2C struct {
	calls  [][]byte
	addrs  []uint16
	failAt int
}

func newFakeI2C() *fakeI2C { return &fakeI2C{failAt: -1} }

func (f *fakeI2C) Tx(addr uint16, w, r []byte) error {
	cp := make([]byte, len(w))
	copy(cp, w)
	f.calls = append(f.calls, cp)
	f.addrs = append(f.addrs, addr)
	if f.failAt == len(f.calls)-1 {
		return errors.New("fake i2c failure")
	}
	return nil
}

// TestFlushPageTwoTransactions pins the SSD1306 wire format: a command window
// and a data window, each starting with its own control byte. A single
// transaction would execute the 0x40 as "set start line" and treat the pixels
// as commands.
func TestFlushPageTwoTransactions(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)

	d.Buffer().Clear()               // all pages zeroed and dirty
	d.Buffer().SetPixel(0, 24, true) // page 3, byte 0, bit 0
	if !d.FlushPage(3) {
		t.Fatal("FlushPage reported failure")
	}

	if len(f.calls) != 2 {
		t.Fatalf("Tx calls = %d, want 2", len(f.calls))
	}
	for i, addr := range f.addrs {
		if addr != 0x3C {
			t.Fatalf("call %d addr = 0x%02X, want 0x3C", i, addr)
		}
	}

	wantCmd := []byte{0x00, 0xB3, 0x00, 0x10} // 0xB0 | page 3
	if !bytes.Equal(f.calls[0], wantCmd) {
		t.Fatalf("command window = % X, want % X", f.calls[0], wantCmd)
	}

	data := f.calls[1]
	if len(data) != 1+128 {
		t.Fatalf("data window len = %d, want 129", len(data))
	}
	if data[0] != 0x40 {
		t.Fatalf("data control byte = 0x%02X, want 0x40", data[0])
	}
	if data[1] != 0x01 {
		t.Fatalf("data[1] = 0x%02X, want 0x01", data[1])
	}
	for i, v := range data[2:] {
		if v != 0 {
			t.Fatalf("data[%d] = 0x%02X, want 0", i+2, v)
		}
	}

	if d.Buffer().Dirty(3) {
		t.Fatal("successful flush must clear the dirty page")
	}
}

// TestFlushPageDataFailureRetries checks that a failed data window leaves the
// page dirty and that a later success clears it.
func TestFlushPageDataFailureRetries(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	d.Buffer().Clear()

	f.failAt = 1 // second call (the data window) fails
	if d.FlushPage(2) {
		t.Fatal("FlushPage must report a data-window failure")
	}
	if len(f.calls) != 2 {
		t.Fatalf("Tx calls = %d, want 2", len(f.calls))
	}
	if !d.Buffer().Dirty(2) {
		t.Fatal("failed flush must keep the page dirty")
	}

	f.failAt = -1
	if !d.FlushPage(2) {
		t.Fatal("retry failed")
	}
	if len(f.calls) != 4 {
		t.Fatalf("Tx calls after retry = %d, want 4", len(f.calls))
	}
	if d.Buffer().Dirty(2) {
		t.Fatal("successful retry must clear the dirty page")
	}
}

// TestFlushPageCommandFailure checks that a failed command window never sends
// the data window and keeps the page dirty.
func TestFlushPageCommandFailure(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	d.Buffer().Clear()

	f.failAt = 0
	if d.FlushPage(0) {
		t.Fatal("FlushPage must report a command-window failure")
	}
	if len(f.calls) != 1 {
		t.Fatalf("Tx calls = %d, want 1", len(f.calls))
	}
	if !d.Buffer().Dirty(0) {
		t.Fatal("failed flush must keep the page dirty")
	}
}

// TestFlushPageOutOfRange rejects invalid pages without touching the bus.
func TestFlushPageOutOfRange(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	if d.FlushPage(-1) || d.FlushPage(8) {
		t.Fatal("out-of-range page accepted")
	}
	if len(f.calls) != 0 {
		t.Fatalf("Tx calls = %d, want 0", len(f.calls))
	}
}

// TestInit checks the setup sequence and the blanking flush: one command
// transaction followed by two transactions per page.
func TestInit(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	if err := d.Init(); err != nil {
		t.Fatalf("Init: %v", err)
	}

	if want := 1 + 2*8; len(f.calls) != want {
		t.Fatalf("Tx calls = %d, want %d", len(f.calls), want)
	}
	init := f.calls[0]
	if init[0] != 0x00 {
		t.Fatalf("init control byte = 0x%02X", init[0])
	}
	if !bytes.Equal(init[1:], initCommands[:]) {
		t.Fatal("init command payload mismatch")
	}

	for page := 0; page < 8; page++ {
		cmd := f.calls[1+2*page]
		wantCmd := []byte{0x00, 0xB0 | byte(page), 0x00, 0x10}
		if !bytes.Equal(cmd, wantCmd) {
			t.Fatalf("page %d command window = % X, want % X", page, cmd, wantCmd)
		}
		data := f.calls[2+2*page]
		if len(data) != 129 || data[0] != 0x40 {
			t.Fatalf("page %d data window header = % X", page, data[:min(2, len(data))])
		}
		for i, v := range data[1:] {
			if v != 0 {
				t.Fatalf("page %d data[%d] = 0x%02X, want blank", page, i, v)
			}
		}
		if d.Buffer().Dirty(page) {
			t.Fatalf("page %d still dirty after Init", page)
		}
	}
}

// TestInitFailureStopsEarly checks that the first I2C error aborts Init.
func TestInitFailureStopsEarly(t *testing.T) {
	f := newFakeI2C()
	f.failAt = 0
	d := New(f, 0x3C)
	if err := d.Init(); err == nil {
		t.Fatal("Init must return the I2C error")
	}
	if len(f.calls) != 1 {
		t.Fatalf("Tx calls = %d, want 1", len(f.calls))
	}
}
