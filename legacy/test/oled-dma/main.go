package main

import (
	"github.com/zombie-k/tinygo/legacy/test/oled-dma/dev"
	"machine"
	"strconv"
	"time"
)

func main() {
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		SCL:       machine.PB6,
		SDA:       machine.PB7,
		Frequency: 400000,
	})

	oled := dev.NewSSD1306I2C(i2c, 0x3C)
	oled.Init()

	oled.Clear(false)
	oled.DrawString(0, 0, "TinyGo + SSD1306")
	oled.DrawString(0, 10, "PB6/PB7 I2C1")
	oled.DrawString(0, 20, "Flush: blocking")
	oled.FlushBlocking()
	time.Sleep(5 * time.Second)

	start := time.Now()
	for {
		start = time.Now()
		oled.Clear(false)
		oled.DrawString(0, 0, "Flush: DMA+IRQ")
		oled.DrawString(0, 10, "tick="+itoa2(uint8(time.Now().Second())))
		oled.FlushDMA()
		uart.Write([]byte("Hello " + strconv.Itoa(int(time.Since(start).Microseconds())) + "us" + ",tick=" + itoa2(uint8(time.Now().Second())) + "\r\n"))
		time.Sleep(35 * time.Millisecond)
	}
}

func itoa2(v uint8) string {
	// 0..59 转换为 "00".."59"
	tens := v / 10
	ones := v % 10
	return string([]byte{'0' + tens, '0' + ones})
}
