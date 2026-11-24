// OLED DMA 冒烟：oleddma 双缓冲 + DMA1_Channel6。
// ./scripts/flash.sh ./firmware/examples/oleddma
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/drivers/oleddma"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	board.DisableJTAG()
	pins := board.Akeman
	oleddma.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{Frequency: 400_000, SCL: pins.I2CSCL, SDA: pins.I2CSDA})
	disp := oleddma.New(machine.I2C1, 0x3C)
	disp.Init()
	n := 0
	for {
		disp.Clear()
		disp.ShowLine(0, "oleddma OK")
		disp.ShowLine(1, "n="+textfmt.Itoa(n))
		_ = disp.FlushAsync()
		disp.WaitIdle()
		n++
		time.Sleep(200 * time.Millisecond)
	}
}
