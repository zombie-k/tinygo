package main

import (
	"machine"
	"time"
)

var (
	uart = machine.UART1
	led  = machine.LED

	// 待测引脚
	pinIrLeft  = machine.PC15
	pinIrRight = machine.PB1
	pinSCL     = machine.PB6
	pinSDA     = machine.PB7
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
}

func main() {
	uart.Write([]byte("\r\n=== HARDWARE DIAGNOSTIC MODE ===\r\n"))
	uart.Write([]byte("请断开所有外设（红外、OLED、PCA9685），仅保留 STM32 核心板进行测试。\r\n"))
	time.Sleep(2 * time.Second)

	for {
		led.Set(!led.Get()) // 心跳闪烁
		uart.Write([]byte("\r\n--- New Scan ---\r\n"))

		// 1. 测试 IR 引脚 (PC15, PB1)
		// 原理：如果引脚悬空，InputPullup 应该读到 1，InputPulldown 应该读到 0。
		// 如果读数锁死（例如 Pullup 读到 0），说明引脚内部对地短路。
		testPin("IR_Left (PC15)", pinIrLeft)
		testPin("IR_Right (PB1)", pinIrRight)

		// 2. 测试 I2C 引脚 (PB6, PB7)
		// 原理同上，I2C 引脚如果是好的，应该能随配置变高变低。
		// 如果 SCL 设为 Pullup 依然是 0，那就是物理短路。
		testPin("I2C_SCL (PB6)", pinSCL)
		testPin("I2C_SDA (PB7)", pinSDA)

		time.Sleep(1 * time.Second)
	}
}

func testPin(name string, p machine.Pin) {
	// 测试 A: 上拉输入 (期望: 悬空时应为 1/High)
	p.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	time.Sleep(10 * time.Millisecond) // 等待电平稳定
	valPullUp := p.Get()

	// 测试 B: 下拉输入 (期望: 悬空时应为 0/Low)
	p.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	time.Sleep(10 * time.Millisecond)
	valPullDown := p.Get()

	// 诊断逻辑
	status := "OK"
	if valPullUp == false && valPullDown == false {
		status = "!! SHORT TO GND (对地短路) !!"
	} else if valPullUp == true && valPullDown == true {
		status = "!! SHORT TO VCC (对电源短路) !!"
	} else if valPullUp == true && valPullDown == false {
		status = "Normal (Floating/OK)" // 正常悬空表现
	} else {
		status = "Unknown State"
	}

	// 打印结果
	// 为了不依赖 fmt 包导致固件过大，手动拼接字符串
	msg := name + ": [PullUp="
	if valPullUp {
		msg += "1"
	} else {
		msg += "0"
	}
	msg += "] [PullDown="
	if valPullDown {
		msg += "1"
	} else {
		msg += "0"
	}
	msg += "] -> " + status + "\r\n"
	uart.Write([]byte(msg))
}
