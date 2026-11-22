package main

import (
	"github.com/zombie-k/tinygo/legacy/pkg/display"
	"github.com/zombie-k/tinygo/legacy/pkg/dwt"
	"machine"
	"time"
)

var (
	i2c  = machine.I2C0
	led  = machine.LED
	uart = machine.UART1
)

func main() {
	i2c.Configure(machine.I2CConfig{Frequency: 400 * 1000})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	time.Sleep(time.Second)
	dwt.Enable()
	uart.Write([]byte("\r\n=== LCD1602 Auto-Scan Diagnostic ===\r\n"))

	lcd, err := display.NewLCD(i2c, 0x27)
	if err != nil {
		uart.Write([]byte("errro"))
	}

	lcd.Print("Hello TinyGo!", "STM32 Ready")

	count := 0
	for {
		led.Set(!led.Get())
		lcd.ShowStatus("AUTO-RUN", int32(count*10))
		count++
		time.Sleep(time.Second)
	}
}
