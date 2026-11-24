// OLED DMA 冒烟：oled 双缓冲 + DMA1_Channel6。
// ./scripts/flash.sh ./firmware/examples/oled
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/drivers/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	board.DisableJTAG()
	pins := board.Akeman
	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{Frequency: 400_000, SCL: pins.I2CSCL, SDA: pins.I2CSDA})
	disp := oled.New(machine.I2C1, 0x3C)
	disp.Init()
	n := 0
	for {
		disp.Clear()
		disp.ShowLine(0, "oled OK")
		disp.ShowLine(1, "n="+textfmt.Itoa(n))
		_ = disp.FlushAsync()
		disp.WaitIdle()
		n++
		time.Sleep(200 * time.Millisecond)
	}
}
