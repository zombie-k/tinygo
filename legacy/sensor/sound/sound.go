package main

import (
	"machine"
	"time"
)

var (
	uart = machine.UART1
	led  = machine.LED
	// [修改] 换一个引脚，防止 PB1 损坏。例如换成 PB5 或其他空闲引脚
	soundSens = machine.PB11

	lastSoundTime time.Time
)

func main() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	soundSens.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	time.Sleep(100 * time.Millisecond)
	uart.Write([]byte("Sound Sensor Test (Pin Changed)...\r\n"))

	err := soundSens.SetInterrupt(machine.PinFalling, func(p machine.Pin) {
		now := time.Now()
		if now.Sub(lastSoundTime) < 100*time.Millisecond {
			return
		}
		lastSoundTime = now
		led.Low() // 亮灯提示
	})

	if err != nil {
		uart.Write([]byte("Interrupt Init Failed!\r\n"))
	}

	for {
		if time.Since(lastSoundTime) < 100*time.Millisecond {
			led.Low()
		} else {
			led.High()
		}
		time.Sleep(10 * time.Millisecond)
	}
}
