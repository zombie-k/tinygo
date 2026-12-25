//go:build tinygo

// Command oled 是 SSD1306 129B 单页 DMA（FlushPageAsync）与 i2cbus 控制优先抢占带板冒烟示例。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.PCB
	board.DisableJTAG()

	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	disp := oled.New(machine.I2C1, 0x3C)
	disp.Init()
	_, _ = pins.UART.Write([]byte("[smoke/oled] 129B single-page DMA ready\r\n"))

	var (
		buf   [32]byte
		frame uint32
		page  uint8
	)
	for {
		if page == 0 {
			disp.Clear()
			disp.ShowLine(0, "OLED PageDMA v2")
			line := append(buf[:0], "Frame: "...)
			line = textfmt.AppendUint32(line, frame)
			disp.ShowLineBytes(2, line)
			disp.ShowLine(4, "129B ~2.9ms/page")
			frame++
		}
		if disp.FlushPageAsync(page) {
			page = (page + 1) & (oled.PAGES - 1)
		}
		if frame%10 == 0 && page == 3 {
			// 验证控制事务抢占后总线自动恢复
			i2cbus.RunControl(func() {
				time.Sleep(100 * time.Microsecond)
			})
		}
		pins.LED.Set(!pins.LED.Get())
		time.Sleep(20 * time.Millisecond)
	}
}
