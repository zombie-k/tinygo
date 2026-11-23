package main

import (
	"machine"
	"time"
)

func main() {
	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	// 配置板载 LED
	led := machine.PC13
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	uart.Write([]byte("Led .."))
	// 2. 死循环闪烁板载 LED，证明程序在跑
	for {
		led.Low() // 亮
		uart.Write([]byte("Led ..\r\n"))
		time.Sleep(500 * time.Millisecond)
		led.High() // 灭
		time.Sleep(500 * time.Millisecond)
	}
}
