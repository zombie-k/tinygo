package main

import (
	"device/arm"
	"machine"
	"time"
	"unsafe"
)

// --- STM32F103 Register Definitions ---
const (
	RCC_BASE       = 0x40021000
	RCC_APB1_RST_R = RCC_BASE + 0x10 // APB1 外设复位寄存器
	RCC_APB1_EN_R  = RCC_BASE + 0x1C // APB1 外设时钟使能寄存器

	TIM3_BASE = 0x40000400
	TIM3CR1   = TIM3_BASE + 0x00
	TIM3EGR   = TIM3_BASE + 0x14
	TIM3CNT   = TIM3_BASE + 0x24
	TIM3PSC   = TIM3_BASE + 0x28
	TIM3ARR   = TIM3_BASE + 0x2C
)

var (
	led  = machine.LED
	uart = machine.UART1

	volatileSink uint32
)

func main() {
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	blink(2, 100*time.Millisecond)
	uart.Write([]byte("\r\n=== TIM3 BARE METAL TEST ===\r\n"))

	// 1. 打印 CPU 频率
	freq := machine.CPUFrequency()
	uart.Write([]byte("\r\n=== DEEP DIAGNOSTIC ===\r\n"))
	uart.Write([]byte("CPU Freq: "))
	printUint32(freq)
	uart.Write([]byte(" Hz\r\n"))

	success := initAndTestTIM3()
	if success {
		uart.Write([]byte("[SUCCESS] TIM3 is Running!\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(50 * time.Millisecond)

			cnt := getTIM3CNT()
			uart.Write([]byte("CNT: "))
			printHex16(cnt)
			uart.Write([]byte("\r\n"))
			// 延时大一点防止串口刷屏太快
			time.Sleep(500 * time.Millisecond)
		}
	} else {
		uart.Write([]byte("[FAILURE] TIM3 is STUCK (0).\r\n"))
		// 失败：LED 慢闪 (1Hz)
		for {
			led.Set(!led.Get())
			time.Sleep(500 * time.Millisecond)
		}
	}
}

func initAndTestTIM3() bool {
	// 强制使用 uint32 操作 RCC，uint16 操作 TIM (符合手册)
	rccEnR := (*uint32)(unsafe.Pointer(uintptr(RCC_APB1_EN_R)))
	rccRstR := (*uint32)(unsafe.Pointer(uintptr(RCC_APB1_RST_R)))

	timCr1 := (*uint32)(unsafe.Pointer(uintptr(TIM3CR1)))
	timPsc := (*uint32)(unsafe.Pointer(uintptr(TIM3PSC)))
	timArr := (*uint32)(unsafe.Pointer(uintptr(TIM3ARR)))
	//timEgR := (*uint32)(unsafe.Pointer(uintptr(TIM3EGR)))
	timCnt := (*uint32)(unsafe.Pointer(uintptr(TIM3CNT)))

	uart.Write([]byte("1. Enable Clock... "))
	*rccEnR |= 1 << 1
	_ = *rccEnR
	uart.Write([]byte("Done. \r\n"))

	uart.Write([]byte("2. Reset Peripheral... "))
	// 2. 【关键】复位外设 (Reset Pulse)
	*rccRstR |= 1 << 1 // 置位复位
	//delay(1000)
	*rccRstR &^= 1 << 1 // 清除复位
	_ = *rccRstR
	uart.Write([]byte("Done.\r\n"))

	uart.Write([]byte("3. Configure Regs... "))
	// 3. 配置参数
	// 72MHz / 72 = 1MHz (1us tick)
	*timPsc = 0
	*timArr = 0xFFFF // 最大重装载值

	// 4. 产生更新事件 (强制加载预分频器)
	//*timEgR |= 1
	//delay(100) // 等待更新生效

	// 5. 开启计数器
	*timCr1 |= 1
	uart.Write([]byte("Done.\r\n"))

	// 6. 验证
	uart.Write([]byte("4. Verifying... "))
	start := *timCnt
	// 延时让它跑一会儿 (纯 CPU 空转，不依赖 time 包)
	delay(1000)
	end := *timCnt

	return end != start
}

func getTIM3CNT() uint16 {
	return *(*uint16)(unsafe.Pointer(uintptr(TIM3CNT)))
}

func blink(times int, delay time.Duration) {
	for i := 0; i < times*2; i++ {
		led.Set(!led.Get())
		time.Sleep(delay)
	}
	led.High()
}

func delay(n int) {
	for i := 0; i < n; i++ {
		arm.Asm("nop")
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
