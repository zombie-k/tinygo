package main

import (
	"machine"
	"time"
)

func main() {
	// 1. 配置板载 LED
	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	// 2. [修改] 这里专门测试 PWM 引脚 (PA0, PA1)
	// 如果 PA0 坏了，我们需要确认它能不能输出高低电平
	pinA0 := machine.PB8
	pinA1 := machine.PB9

	pinA0.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pinA1.Configure(machine.PinConfig{Mode: machine.PinOutput})

	// 串口配置 (用于看日志)
	uart := machine.UART2
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	for {
		// --- 状态 1: 全高 (3.3V) ---
		uart.Write([]byte("Testing: PA0=High, PA1=High\r\n"))
		pinA0.High()
		pinA1.High()
		led.Low() // 亮灯

		// 保持 4 秒，给你充足的时间去测电压
		time.Sleep(4 * time.Second)

		// --- 状态 2: 全低 (0V) ---
		uart.Write([]byte("Testing: PA0=Low,  PA1=Low\r\n"))
		pinA0.Low()
		pinA1.Low()
		led.High() // 灭灯

		// 保持 4 秒
		time.Sleep(4 * time.Second)
	}
}
