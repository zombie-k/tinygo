package mpudmp

import (
	"github.com/zombie-k/tinygo/pkg/i2cbus"
)

type i2cBus interface {
	Tx(addr uint16, w, r []byte) error
}

func (d *Dev) writeReg(reg, value uint8) error {
	var err error
	i2cbus.RunControl(func() {
		err = writeRegRaw(d.bus, d.addr, reg, value)
	})
	return err
}

func (d *Dev) readReg(reg uint8) (uint8, error) {
	var v uint8
	var err error
	i2cbus.RunControl(func() {
		v, err = readRegRaw(d.bus, d.addr, reg)
	})
	return v, err
}

func (d *Dev) readBlock(reg uint8, buf []byte) error {
	var err error
	i2cbus.RunControl(func() {
		err = readBlockRaw(d.bus, d.addr, reg, buf)
	})
	return err
}

func writeRegRaw(bus i2cBus, addr uint16, reg, value uint8) error {
	return bus.Tx(addr, []byte{reg, value}, nil)
}

func readRegRaw(bus i2cBus, addr uint16, reg uint8) (uint8, error) {
	buf := []byte{0}
	err := bus.Tx(addr, []byte{reg}, buf)
	return buf[0], err
}

func readBlockRaw(bus i2cBus, addr uint16, reg uint8, buf []byte) error {
	return bus.Tx(addr, []byte{reg}, buf)
}
