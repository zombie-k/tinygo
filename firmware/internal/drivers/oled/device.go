// Package oled drives a 128x64 SSD1306 OLED over an I2C bus one page at a
// time.
//
// There is no DMA, no interrupt handler and no bus arbitration: every write
// happens on the caller's goroutine (the firmware main loop), so display
// traffic can never preempt or starve the control path. A page flush is two
// blocking transactions (a 4-byte command window followed by the 129-byte data
// window, 133 bytes total, about 3.3 ms at 400 kHz), because a single control
// byte covers the whole transaction and command bytes cannot be mixed with
// pixel data. The caller decides when to draw (fb.Buffer) and which page to
// flush next.
package oled

import (
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
)

const (
	controlCommand = 0x00 // Co=0, D/C#=0: the following bytes are commands
	controlData    = 0x40 // Co=0, D/C#=1: the following bytes are GDDRAM data

	// pageCommandLen is the command window of a page flush: 0x00 (commands),
	// 0xB0|page (set page), 0x00/0x10 (column 0).
	pageCommandLen = 4
	// pageDataLen is the data window: 0x40 (data follows) plus one page.
	pageDataLen = 1 + fb.Width
)

// I2C is the subset of machine.I2C that the panel needs. Keeping the interface
// narrow lets the driver run against a fake bus on the host; machine.I2C
// (including *machine.I2C) satisfies it directly.
type I2C interface {
	Tx(addr uint16, w, r []byte) error
}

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
	i2c  I2C
	addr uint8
	buf  fb.Buffer
}

// New wraps an I2C bus and the 7-bit panel address (normally 0x3C). It does
// no I/O; call Init to power the panel up.
func New(i2c I2C, addr uint8) *Device {
	return &Device{i2c: i2c, addr: addr}
}

// Buffer exposes the framebuffer that callers draw into with fb.ShowLine,
// fb.ShowLineBytes, fb.SetPixel and friends. Drawing never touches the bus.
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

// FlushPage sends one framebuffer page to the panel as two transactions:
//
//	command window: 0x00, 0xB0|page, 0x00, 0x10
//	data window:    0x40, 128 data bytes
//
// The split is required by the protocol: the first byte of a transaction is a
// control byte that selects command (0x00, Co=0) or data (0x40, Co=0) mode for
// every following byte until STOP. Mixing both in one write would execute the
// pixel bytes as commands.
//
// Both buffers are stack arrays. It reports false for an out-of-range page or
// an I2C error; the dirty flag is cleared only after both transactions
// succeed, so a failed page is retried on the next call.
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

// flushPage performs the two bus transactions without touching the dirty flag.
func (d *Device) flushPage(page int) error {
	cmd := [pageCommandLen]byte{
		controlCommand,
		0xB0 | byte(page), // set GDDRAM page start
		0x00,              // column address low nibble = 0
		0x10,              // column address high nibble = 0
	}
	if err := d.i2c.Tx(uint16(d.addr), cmd[:], nil); err != nil {
		return err
	}

	var data [pageDataLen]byte
	data[0] = controlData
	copy(data[1:], d.buf.Page(page))
	return d.i2c.Tx(uint16(d.addr), data[:], nil)
}
