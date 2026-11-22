package main

import (
	"machine"
	"time"
)

// 使用最原始的 GPIO 控制，不经过 motor 库
var (
	uart = machine.UART1 // PA9/PA10

	// 模拟 PWM 全速 (直接当 GPIO 用，输出高电平)
	// 请确保 L298N 的 ENA/ENB 跳线帽已拔掉，并连接到这两个引脚
	pwmA = machine.PB8
	pwmB = machine.PB9

	// 方向引脚
	in1 = machine.PB14
	in2 = machine.PB15
	in3 = machine.PB13
	in4 = machine.PB12
)

func main() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	// 全部配置为输出
	pins := []machine.Pin{pwmA, pwmB, in1, in2, in3, in4}
	for _, p := range pins {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low() // 默认全停
	}

	time.Sleep(1 * time.Second)
	uart.Write([]byte("\r\n=== Motor Pin Diagnostic ===\r\n"))

	// 1. 先把油门踩到底 (ENA/ENB 拉高)
	// 如果这一步车就动了，说明 IN 引脚有漏电/短路
	uart.Write([]byte("Enable High (Motors should stay still)...\r\n"))
	pwmA.High()
	pwmB.High()
	time.Sleep(2 * time.Second)

	for {
		// --- 测试左轮正转 ---
		uart.Write([]byte("Test 1: PA2 (IN1) HIGH -> Expect LEFT Forward\r\n"))
		in1.High()
		in2.Low()
		time.Sleep(5 * time.Second)
		stopAll()

		// --- 测试左轮反转 ---
		uart.Write([]byte("Test 2: PA3 (IN2) HIGH -> Expect LEFT Backward\r\n"))
		in1.Low()
		in2.High()
		time.Sleep(5 * time.Second)
		stopAll()
	}
}

func stopAll() {
	in1.Low()
	in2.Low()
	in3.Low()
	in4.Low()
	time.Sleep(1 * time.Second)
}
