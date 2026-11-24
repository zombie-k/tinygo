package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/pkg/dwt"
)

/*
************************************************
0xBA45FF00 ：开关	0xB946FF00 ：Mode	0xB847FF00 ：静音
0xBB44FF00 ：下一首	0xBF40FF00 ：快退	0xBC43FF00 ：快进
0xF807FF00 ：EQ		0xEA15FF00 ：VOL-	0xF609FF00 ：VOL+
0xE916FF00 ：0		0xE619FF00 ：RPT	0xF20DFF00 ：U/SD
0xF30CFF00 ：1		0xE718FF00 ：2		0xA15EFF00 ：3
0xF708FF00 ：4		0xE31CFF00 ：5		0xA55AFF00 ：6
0xBD42FF00 ：7		0xAD52FF00 ：8		0xB54AFF00 ：9

	************************************************
*/
const (
	NEC_HEADER = 13500
	NEC_REPEAT = 11250
	NEC_BIT1   = 2250
	NEC_BIT0   = 1120
	TOLERANCE  = 350 // 稍微放宽容差到 350us
)

var (
	uart = machine.UART1
	led  = machine.LED
	ir   = machine.PB12

	lastTime uint32
	buffer   uint32
	bitCount int
)

func main() {
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	ir.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	dwt.Enable()

	// NEC 协议的每一位都是从下降沿开始的
	// 我们测量两个下降沿之间的时间间隔来判断是 Header, 1 还是 0
	ir.SetInterrupt(machine.PinFalling, handleInterrupt)

	uart.Write([]byte("IR Ready.\r\n"))
	for {
		time.Sleep(1 * time.Second)
	}
}

// 辅助函数：判断时间是否在允许误差范围内
func match(val, target uint32) bool {
	if val > target {
		return val-target < TOLERANCE
	}
	return target-val < TOLERANCE
}

func handleInterrupt(p machine.Pin) {
	now := dwt.Get()

	// 计算距离上次下降沿的时间 (微秒)
	diff := now - lastTime
	lastTime = now

	us := dwt.CyclesToMicros(diff)

	// --- 状态机解析 ---

	// 1. 检查引导码 (Start Bit)
	if match(us, NEC_HEADER) {
		buffer = 0
		bitCount = 0
		return
	}

	// 2. 检查重复码 (按住不放)
	if match(us, NEC_REPEAT) {
		return
	}

	// 3. 解析数据位
	if bitCount < 32 {
		if match(us, NEC_BIT1) {
			// 逻辑 1
			// 标准 NEC 协议是 LSB First (低位在前)，先收到的是 bit0
			buffer |= (1 << bitCount)
			bitCount++
		} else if match(us, NEC_BIT0) {
			// 逻辑 0
			// 默认为0，无需操作 (因为 buffer 初始化为 0)
			bitCount++
		} else {
			// 遇到不符合规范的脉宽（噪声），立即重置状态机！
			// 这能防止"坏点"被忽略，导致后面的位前移，拼凑出错误数据
			bitCount = 0
			buffer = 0
		}

		// 4. 接收完整 (32位)
		if bitCount == 32 {
			printCode(buffer)
			bitCount = 0
		}
	}
}

func printCode(code uint32) {
	uart.Write([]byte("Code: 0x"))

	digits := "0123456789ABCDEF"
	for i := 7; i >= 0; i-- {
		shift := i * 4
		val := (code >> shift) & 0xF
		uart.Write([]byte{digits[val]})
	}
	uart.Write([]byte("\r\n"))
}
