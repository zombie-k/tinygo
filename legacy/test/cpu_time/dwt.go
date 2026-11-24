package main

import (
	"device/arm"
	"machine"
	"time"
	"unsafe"
)

// --- DWT 寄存器定义 ---
const (
	DEMCR      = 0xE000EDFC // DEBUG Exception and Monitor Control Register
	DWT_CTRL   = 0xE0001000 // DWT Control Register
	DWT_CYCCNT = 0xE0001004 // DWT Cycle Count Register
	DWT_LAR    = 0xE000FB00 // Lock Access Register (部分芯片需要解锁)
)

var (
	led  = machine.LED
	uart = machine.UART1
)

func main() {
	machine.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	// 等待串口稳定
	time.Sleep(500 * time.Millisecond)
	uart.Write([]byte("\r\n=== DWT HARDWARE TEST ===\r\n"))

	success := testDWT()

	if success {
		uart.Write([]byte("[SUCCESS] DWT is Alive! \r\n"))
		// 成功：快闪
		for {
			led.Set(!led.Get())
			time.Sleep(50 * time.Millisecond)

			// 持续打印计数值，证明它在增加
			cnt := getCycles()
			uart.Write([]byte("CYCCNT: "))
			printUint32(cnt)
			uart.Write([]byte("\r\n"))
			time.Sleep(500 * time.Millisecond)
		}
	} else {
		uart.Write([]byte("[FAILURE] DWT is Dead (HARDWARE Missing).\r\n"))
		// 失败：慢闪
		for {
			led.Set(!led.Get())
			time.Sleep(500 * time.Millisecond)
		}
	}
}

func testDWT() bool {
	// 1. 软件解锁 (Lock Access)
	// 虽然 STM32F103 官方手册没强调这个，但某些 Cortex-M3/M4 核心如果不解锁就无法写 DWT
	// 写入 0xC5ACCE55 解锁
	lar := (*uint32)(unsafe.Pointer(uintptr(DWT_LAR)))
	*lar = 0xC5ACCE55

	// 2. 开启 TRCENA (Trace Enable)
	// 必须先开启调试单元时钟
	demcr := (*uint32)(unsafe.Pointer(uintptr(DEMCR)))
	*demcr |= 0x01000000

	// 读回检查 (看看位是否写进去了)
	if (*demcr & 0x01000000) == 0 {
		uart.Write([]byte("Error: TRCENA bit failed to set.\r\n"))
	}

	// 3. 开启 CYCCNTENA (Cycle Count Enable)
	dwtCtrl := (*uint32)(unsafe.Pointer(uintptr(DWT_CTRL)))
	*dwtCtrl |= 1

	// 读回检查
	if (*dwtCtrl & 1) == 0 {
		uart.Write([]byte("Error: CYCCNTENA bit failed to set.\r\n"))
	}

	uart.Write([]byte("Testing Counter...\r\n"))

	// 4. 验证计数
	start := getCycles()

	// [关键] 使用 NOP 指令消耗时间，绝对防止编译器优化
	// 延时约 1ms
	for i := 0; i < 72000; i++ {
		arm.Asm("nop")
	}

	end := getCycles()

	uart.Write([]byte("Start: "))
	printUint32(start)
	uart.Write([]byte("\r\nEnd:   "))
	printUint32(end)
	uart.Write([]byte("\r\n"))

	return start != end
}

// 强制内联读取寄存器
func getCycles() uint32 {
	return *(*uint32)(unsafe.Pointer(uintptr(DWT_CYCCNT)))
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
