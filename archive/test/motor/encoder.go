package main

import (
	"machine"
	"strconv"
	"sync/atomic"
	"time"
)

var (
	count uint32
	uart  = machine.UART1
	led   = machine.LED
)

func main() {
	en1 := machine.B11

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	en1.Configure(machine.PinConfig{Mode: machine.PinInput})

	time.Sleep(100 * time.Millisecond) // 等待串口稳定
	uart.Write([]byte("Motor Encoder Test Start...\r\n"))
	en1.Low()

	isp := func(pin machine.Pin) {
		if pin.Get() {
			atomic.StoreUint32(&count, 0)
		} else {
			atomic.StoreUint32(&count, 1)
		}
		//atomic.AddUint32(&count, 1)
		led.Set(!led.Get())
	}

	en1.SetInterrupt(machine.PinFalling, isp)

	ticker := time.NewTicker(100 * time.Millisecond)
	var lastCount uint32
	for {
		<-ticker.C
		current := atomic.LoadUint32(&count)
		if current != lastCount {
			lastCount = current
			//diff := current - lastCount
			//lastCount = current
			//msg := "Total:" + strconv.Itoa(int(current)) +
			//	"| Delta:" + strconv.Itoa(int(diff)) + "\r\n"
			//uart.Write([]byte(msg))
			uart.Write([]byte("Sound detect " + strconv.Itoa(int(current)) + "\r\n"))
		}

	}
}
