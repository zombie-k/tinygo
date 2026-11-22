package main

import (
	"machine"
	"time"

	"tinygo.org/x/drivers/ssd1306"
)

func main() {
	machine.I2C0.Configure(machine.I2CConfig{
		Frequency: 400 * 1000,
	})

	display := ssd1306.NewI2C(machine.I2C0)
	display.Configure(ssd1306.Config{
		Width:  128,
		Height: 64,
	})

	display.ClearDisplay()
	display.SetCursor(0, 0)
	display.WriteString("Hello TinyGo!")
	display.Display()

	for {
		time.Sleep(time.Second)
	}
}
