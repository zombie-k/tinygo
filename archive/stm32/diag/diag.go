package main

import (
	"machine"
	"strconv"
	"time"
)

var (
	uart = machine.UART1
	led  = machine.LED
)

// 定义需要测试的引脚列表
// 跳过了 PA9, PA10 (UART1) 和 PA13, PA14 (SWD)
var pinsToTest = []struct {
	name string
	pin  machine.Pin
}{
	// --- Port A ---
	{"PA0 ", machine.PA0}, {"PA1 ", machine.PA1}, {"PA2 ", machine.PA2}, {"PA3 ", machine.PA3},
	{"PA4 ", machine.PA4}, {"PA5 ", machine.PA5}, {"PA6 ", machine.PA6}, {"PA7 ", machine.PA7},
	{"PA8 ", machine.PA8},
	// PA9/PA10 是串口，跳过
	{"PA11", machine.PA11}, {"PA12", machine.PA12},
	// PA13/PA14 是调试口，跳过
	{"PA15", machine.PA15},

	// --- Port B ---
	{"PB0 ", machine.PB0}, {"PB1 ", machine.PB1}, {"PB2 ", machine.PB2}, {"PB3 ", machine.PB3},
	{"PB4 ", machine.PB4}, {"PB5 ", machine.PB5}, {"PB6 ", machine.PB6}, {"PB7 ", machine.PB7},
	{"PB8 ", machine.PB8}, {"PB9 ", machine.PB9}, {"PB10", machine.PB10}, {"PB11", machine.PB11},
	{"PB12", machine.PB12}, {"PB13", machine.PB13}, {"PB14", machine.PB14}, {"PB15", machine.PB15},

	// --- Port C ---
	{"PC13", machine.PC13}, // 板载 LED
	{"PC14", machine.PC14}, // 晶振脚 (可能受晶振电路影响)
	{"PC15", machine.PC15}, // 晶振脚
}

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
}

func main() {
	// 等待串口连接
	time.Sleep(2 * time.Second)
	printStr("\r\n===================================\r\n")
	printStr("=== STM32 全引脚健康度自动体检 ===\r\n")
	printStr("===================================\r\n")
	printStr("⚠️ 警告：请务必断开板子上除 串口/电源 外的所有连线！\r\n")
	printStr("⚠️ 警告：否则外部电路会干扰测试结果。\r\n")
	printStr("3秒后开始测试...\r\n")

	for i := 3; i > 0; i-- {
		printStr(strconv.Itoa(i) + "...\r\n")
		time.Sleep(1 * time.Second)
	}

	for {
		led.Set(!led.Get()) // 心跳灯
		printStr("\r\n--- 开始新一轮扫描 ---\r\n")

		errorCount := 0

		for _, p := range pinsToTest {
			res := testSinglePin(p.name, p.pin)
			if !res {
				errorCount++
			}
			// 给一点时间让电压稳定，也防止串口输出太快
			time.Sleep(20 * time.Millisecond)
		}

		printStr("-----------------------------------\r\n")
		if errorCount == 0 {
			printStr("✅ 恭喜！所有被测引脚均正常 (悬空状态)。\r\n")
		} else {
			printStr("❌ 检测到 " + strconv.Itoa(errorCount) + " 个异常引脚，请检查硬件！\r\n")
		}

		time.Sleep(5 * time.Second)
	}
}

// testSinglePin 测试单个引脚并打印结果
// 返回 true 表示正常，false 表示异常
func testSinglePin(name string, p machine.Pin) bool {
	// 1. 测试上拉 (PullUp)
	// 正常悬空引脚应该被拉高到 1 (True)
	// 如果读到 0，说明引脚内部对地短路
	p.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	time.Sleep(5 * time.Millisecond) // 电荷稳定时间
	valPullUp := p.Get()

	// 2. 测试下拉 (PullDown)
	// 正常悬空引脚应该被拉低到 0 (False)
	// 如果读到 1，说明引脚内部对电源短路
	p.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	time.Sleep(5 * time.Millisecond)
	valPullDown := p.Get()

	// 3. 恢复浮空输入 (保护)
	p.Configure(machine.PinConfig{Mode: machine.PinInput})

	// 结果判定
	status := ""
	isOk := false

	if valPullUp == true && valPullDown == false {
		status = "OK (正常)"
		isOk = true
	} else if valPullUp == false && valPullDown == false {
		status = "❌ 对地短路 (GND Stuck)"
	} else if valPullUp == true && valPullDown == true {
		status = "❌ 对电源短路 (VCC Stuck)"
	} else {
		// PullUp=0, PullDown=1 这种情况物理上几乎不可能发生，除非引脚逻辑反了
		status = "❓ 未知异常"
	}

	// 格式化输出
	// [引脚名]: [1][0] -> 结果
	msg := name + ": [UP="
	if valPullUp {
		msg += "1"
	} else {
		msg += "0"
	}
	msg += "] [DOWN="
	if valPullDown {
		msg += "1"
	} else {
		msg += "0"
	}
	msg += "] -> " + status + "\r\n"

	printStr(msg)
	return isOk
}

// 简单的串口打印辅助函数
func printStr(s string) {
	uart.Write([]byte(s))
}
