// PS2 冒烟：保留 bak 已测 playstation 驱动路径。
// ./scripts/flash.sh ./examples/ps2
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oleddma"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tool"
)

func main() {
	board.DisableJTAG()
	_ = dwt.Enable()
	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins := board.Akeman
	machine.I2C1.Configure(machine.I2CConfig{Frequency: 400_000, SCL: pins.I2CSCL, SDA: pins.I2CSDA})
	oled := oleddma.New(machine.I2C1, 0x3C)
	oled.Init()
	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	for {
		ok := pad.ReadGamepad(false, 0)
		oled.Clear()
		if ok {
			oled.ShowLine(0, "PS2 OK")
			oled.ShowLine(1, "LX:"+tool.Itoa(int(pad.Analog(ps2.PSS_LX))))
			oled.ShowLine(2, "LY:"+tool.Itoa(int(pad.Analog(ps2.PSS_LY))))
			led.Low()
		} else {
			oled.ShowLine(0, "PS2 ...")
			led.High()
		}
		oled.Flush()
		time.Sleep(50 * time.Millisecond)
	}
}
