// OLED DMA 冒烟：保留 bak 已测 oleddma 路径。
// ./scripts/flash.sh ./examples/oleddma
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oleddma"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tool"
)

func main() {
	board.DisableJTAG()
	pins := board.Akeman
	machine.I2C1.Configure(machine.I2CConfig{Frequency: 400_000, SCL: pins.I2CSCL, SDA: pins.I2CSDA})
	oled := oleddma.New(machine.I2C1, 0x3C)
	oled.Init()
	n := 0
	for {
		oled.Clear()
		oled.ShowLine(0, "oleddma OK")
		oled.ShowLine(1, "n="+tool.Itoa(n))
		_ = oled.FlushAsync()
		oled.WaitIdle()
		n++
		time.Sleep(200 * time.Millisecond)
	}
}
