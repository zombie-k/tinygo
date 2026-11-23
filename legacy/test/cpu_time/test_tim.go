package main

import (
	"machine"
	"time"
	"unsafe"
)

// --- 寄存器定义 ---
const (
	RCC_BASE     = 0x40021000
	RCC_APB2RSTR = RCC_BASE + 0x0C
	RCC_APB1RSTR = RCC_BASE + 0x10
	RCC_APB2ENR  = RCC_BASE + 0x18
	RCC_APB1ENR  = RCC_BASE + 0x1C

	TIM3_BASE = 0x40000400
)

var (
	led  = machine.LED
	uart = machine.UART1
)

func main() {
	machine.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	// 1. 打印 CPU 频率
	freq := machine.CPUFrequency()
	uart.Write([]byte("\r\n=== DEEP DIAGNOSTIC ===\r\n"))
	uart.Write([]byte("CPU Freq: "))
	printUint32(freq)
	uart.Write([]byte(" Hz\r\n"))

	// 2. 诊断 TIM3
	diagnoseTIM3()

	uart.Write([]byte("=== END ===\r\n"))
	for {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
}

func diagnoseTIM3() {
	uart.Write([]byte("Target: TIM3\r\n"))

	// 指针
	rccEnr := (*uint32)(unsafe.Pointer(uintptr(RCC_APB1ENR)))
	rccRstr := (*uint32)(unsafe.Pointer(uintptr(RCC_APB1RSTR)))

	timCr1 := (*uint16)(unsafe.Pointer(uintptr(TIM3_BASE + 0x00)))
	timSr := (*uint16)(unsafe.Pointer(uintptr(TIM3_BASE + 0x10)))
	timEgr := (*uint16)(unsafe.Pointer(uintptr(TIM3_BASE + 0x14)))
	timCnt := (*uint16)(unsafe.Pointer(uintptr(TIM3_BASE + 0x24)))
	timPsc := (*uint16)(unsafe.Pointer(uintptr(TIM3_BASE + 0x28)))
	timArr := (*uint16)(unsafe.Pointer(uintptr(TIM3_BASE + 0x2C)))

	// 1. 复位 & 开启时钟
	*rccRstr |= (1 << 1)
	delay(100)
	*rccRstr &^= (1 << 1)
	*rccEnr |= (1 << 1)
	_ = *rccEnr // 读回

	// 2. 配置 (PSC=0 全速, ARR=最大)
	*timPsc = 0
	*timArr = 0xFFFF

	// 3. 强制更新
	*timEgr |= 1
	delay(100) // 等待更新生效

	// 4. 开启计数
	*timCr1 |= 1

	uart.Write([]byte("Timer Enabled. Wait 100ms...\r\n"))

	// 5. 记录状态
	start := *timCnt
	// 这里用 time.Sleep，因为 machine.CPUFrequency 如果不对，delayLoop 也不准
	// 我们用系统滴答来延时
	//time.Sleep(100 * time.Millisecond)
	delay(1000000)
	end := *timCnt

	cr1Val := *timCr1
	srVal := *timSr

	// 6. 报告
	uart.Write([]byte("CR1 (Control): 0x"))
	printHex16(cr1Val) // 应该是 0x0001 (CEN=1)
	uart.Write([]byte("\r\nSR  (Status):  0x"))
	printHex16(srVal)
	uart.Write([]byte("\r\n"))

	uart.Write([]byte("Start CNT: 0x"))
	printHex16(start)
	uart.Write([]byte("\r\nEnd   CNT: 0x"))
	printHex16(end)
	uart.Write([]byte("\r\n"))

	if start != end {
		uart.Write([]byte("RESULT: MOVED! \r\n"))
	} else {
		uart.Write([]byte("RESULT: FROZEN.\r\n"))
	}
}

func delay(n int) {
	for i := 0; i < n; i++ {
		_ = *(*uint32)(unsafe.Pointer(uintptr(RCC_BASE)))
	}
}

func printHex16(v uint16) {
	digits := "0123456789ABCDEF"
	buf := []byte{
		digits[(v>>12)&0xF], digits[(v>>8)&0xF],
		digits[(v>>4)&0xF], digits[v&0xF],
	}
	uart.Write(buf)
}

func printUint32(v uint32) {
	if v == 0 {
		uart.Write([]byte("0"))
		return
	}
	var buf [10]byte
	i := 10
	for v > 0 {
		i--
		buf[i] = byte(v%10) + '0'
		v /= 10
	}
	uart.Write(buf[i:])
}
