package main

import (
	"machine"
	"time"
)

// 请根据你实际使用的串口修改这里
var uart = machine.UART1 // PA9(TX) - PA10(RX)
//var uart = machine.UART2 // PB10(TX) - PB11(RX) (你之前代码似乎改成了这个)

var led = machine.LED

func main() {
	// 配置串口
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	// 配置 LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	// 启动闪烁提示程序已运行 (快闪 5 次)
	for i := 0; i < 10; i++ {
		led.Set(!led.Get())
		time.Sleep(50 * time.Millisecond)
	}
	led.High() // 灭灯

	// 此时请确保 TX 和 RX 已经短接
	// 延时等待连接稳定
	time.Sleep(1 * time.Second)

	counter := byte(0)

	for {
		// 1. 发送数据
		uart.WriteByte(counter)

		// 2. 尝试接收 (给一点时间传输)
		time.Sleep(10 * time.Millisecond)

		if uart.Buffered() > 0 {
			b, _ := uart.ReadByte()

			// 3. 验证数据
			if b == counter {
				// 成功！自发自收通过，硬件完好
				// 翻转 LED 状态：如果 LED 持续有节奏闪烁，说明串口是好的
				led.Set(!led.Get())
			} else {
				// 数据错乱 (可能是波特率误差或干扰)
				// 这里的逻辑是不闪烁，或者你可以加个长亮逻辑
			}
		}

		counter++
		if counter > 9 {
			counter = 0
		}

		// 稍微慢一点，每 200ms 测试一次
		time.Sleep(200 * time.Millisecond)
	}
}
