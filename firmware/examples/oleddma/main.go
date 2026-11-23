// OLED DMA 冒烟：保留 bak 已测 oleddma 路径。
// ./scripts/flash.sh ./firmware/examples/oleddma
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oleddma"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tool"
)

func main() {
	board.DisableJTAG()
	pins := board.Akeman
	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{Frequency: 400_000, SCL: pins.I2CSCL, SDA: pins.I2CSDA})
	disp := oleddma.New(machine.I2C1, 0x3C)
	disp.Init()
	n := 0
	for {
		disp.Clear()
		disp.ShowLine(0, "oleddma OK")
		disp.ShowLine(1, "n="+tool.Itoa(n))
		_ = disp.FlushAsync()
		disp.WaitIdle()
		n++
		time.Sleep(200 * time.Millisecond)
	}
}
