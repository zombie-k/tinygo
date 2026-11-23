package main

import (
	"machine"
	"strconv"
	"time"
)

var (
	uart = machine.UART1
	//irSensor = machine.PC15
	irSensor = machine.PB1
	led      = machine.LED
)

var (
// eventChan = make(chan bool, 10)
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	//irSensor.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	//irSensor.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
}

func callback(pin machine.Pin) {
	// 1. 立即读取当前状态
	// false (Low) = 有障碍, true (High) = 无障碍
	val := pin.Get()

	// 2. 立即控制 LED (这是极快的硬件操作，适合放在中断里)
	// 如果 val 是 false (有障碍)，Set(false) 会输出低电平，点亮 LED
	led.Set(val)

	// 3. 通知主循环
	// 使用 select + default 模式进行非阻塞发送
	// 如果主循环处理不过来 (channel 满了)，直接丢弃这次通知，千万不能卡死在这里
	select {
	//case eventChan <- val:
	default:
	}
}

func main() {
	_, _ = uart.Write([]byte("IR Sensor Test Start...\r\n"))
	irSensor.Configure(machine.PinConfig{Mode: machine.PinOutput})
	irSensor.Low()
	println("ir sensor1: ", irSensor.Get())
	irSensor.Low()
	println("ir sensor2: ", irSensor.Get())
	irSensor.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	println("ir sensor3: ", irSensor.Get())
	//_ = irSensor.SetInterrupt(machine.PinToggle, callback)
	//irSensor.High()
	//lastStableState := true
	//for {
	//	<-eventChan
	//	time.Sleep(10 * time.Millisecond)
	//
	//	currentState := irSensor.Get()
	//	if currentState != lastStableState {
	//		lastStableState = currentState
	//		if !currentState {
	//			uart.Write([]byte("IRQ: 发现障碍物!\r\n"))
	//		} else {
	//			uart.Write([]byte("IRQ: 障碍物已离开\r\n"))
	//		}
	//	}
	//}

	lastState := false
	for {
		t := time.Now()
		// 直接读取原始电平状态
		// true = High (高电平), false = Low (低电平)
		pinState := irSensor.Get()
		d := time.Since(t).Microseconds()
		if lastState != pinState {
			lastState = pinState
			if !pinState {
				led.Low()
				uart.Write([]byte("状态: Low (0) -> 检测到障碍物" + strconv.Itoa(int(d)) + "\r\n"))
			} else {
				led.High() // 熄灭 LED
				uart.Write([]byte("状态: High (1) -> 无障碍" + strconv.Itoa(int(d)) + "\r\n"))
			}
		}
		time.Sleep(400 * time.Millisecond)
	}
}
