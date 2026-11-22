// Package oled drives a 128x64 SSD1306 OLED over machine.I2C one page at a
// time.
//
// There is no DMA, no interrupt handler and no bus arbitration: every write
// happens on the caller's goroutine (the firmware main loop), so display
// traffic can never preempt or starve the control path. FlushPage sends 133
// bytes in a single blocking transaction (about 3.3 ms at 400 kHz). The
// caller decides when to draw (fb.Buffer) and which page to flush next.
package oled

import (
	"machine"

	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
)

const (
	controlCommand = 0x00 // Co=0, D/C#=0: the following bytes are commands
	controlData    = 0x40 // Co=0, D/C#=1: the following bytes are GDDRAM data

	// flushOverhead is the command/control prefix of a page flush:
	// 0x00 (commands), 0xB0|page (set page), 0x00/0x10 (column 0),
	// 0x40 (data follows).
	flushOverhead = 5
)

// initCommands is the 128x64 SSD1306 power-on sequence: display off, clock,
// multiplex 64, no offset, start line 0, internal charge pump, page
// addressing mode (0x20 0x02, so 0xB0|page selects the write page), segment
// remap / COM scan direction matching the PCB, COM pins, contrast, precharge,
// VCOMH, display from RAM, normal polarity, display on.
var initCommands = [...]byte{
	0xAE,
	0xD5, 0x80,
	0xA8, 0x3F,
	0xD3, 0x00,
	0x40,
	0x8D, 0x14,
	0x20, 0x02,
	0xA1,
	0xC8,
	0xDA, 0x12,
	0x81, 0xCF,
	0xD9, 0xF1,
	0xDB, 0x40,
	0xA4,
	0xA6,
	0xAF,
}

// Device is one SSD1306 panel on an I2C bus. The I2C bus must already be
// configured by the caller (PB6/PB7 at 400 kHz on the cars).
type Device struct {
	i2c  *machine.I2C
	addr uint8
	buf  fb.Buffer
}

// New wraps an I2C bus and the 7-bit panel address (normally 0x3C). It does
// no I/O; call Init to power the panel up.
func New(i2c *machine.I2C, addr uint8) *Device {
	return &Device{i2c: i2c, addr: addr}
}

// Buffer exposes the framebuffer that callers draw into with fb.ShowLine,
// fb.SetPixel and friends. Drawing never touches the bus.
func (d *Device) Buffer() *fb.Buffer {
	return &d.buf
}

// Init sends the SSD1306 setup sequence and blanks the panel by flushing all
// 8 pages of a cleared framebuffer. It returns the first I2C error; on error
// the panel may be partially initialised and the caller decides whether to
// retry or run without a display.
func (d *Device) Init() error {
	var tx [1 + len(initCommands)]byte
	tx[0] = controlCommand
	copy(tx[1:], initCommands[:])
	if err := d.i2c.Tx(uint16(d.addr), tx[:], nil); err != nil {
		return err
	}

	d.buf.Clear()
	for page := 0; page < fb.Pages; page++ {
		if err := d.flushPage(page); err != nil {
			return err
		}
		d.buf.ClearDirty(page)
	}
	return nil
}

// FlushPage sends one framebuffer page to the panel:
//
//	0x00, 0xB0|page, 0x00, 0x10, 0x40, 128 data bytes
//
// All 133 bytes travel in one I2C transaction from a stack array. It reports
// false for an out-of-range page or an I2C error; the dirty flag is cleared
// only on success, so a failed page is retried on the next call.
func (d *Device) FlushPage(page int) bool {
	if page < 0 || page >= fb.Pages {
		return false
	}
	if err := d.flushPage(page); err != nil {
		return false
	}
	d.buf.ClearDirty(page)
	return true
}

// flushPage performs the bus transaction without touching the dirty flag.
func (d *Device) flushPage(page int) error {
	var tx [flushOverhead + fb.Width]byte
	tx[0] = controlCommand
	tx[1] = 0xB0 | byte(page) // set GDDRAM page start
	tx[2] = 0x00              // column address low nibble = 0
	tx[3] = 0x10              // column address high nibble = 0
	tx[4] = controlData
	copy(tx[flushOverhead:], d.buf.Page(page))
	return d.i2c.Tx(uint16(d.addr), tx[:], nil)
}
