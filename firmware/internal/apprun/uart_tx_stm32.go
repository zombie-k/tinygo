//go:build stm32 && stm32f103

package apprun

import (
	"device/stm32"
	"machine"
)

// uartSpinLimit 是单字节等待 USART1 TXE 的最大轮询次数（72MHz 下约 0.5–1ms，
// 远大于 115200bps 单字节 87µs 传输时间，同时保证串口背压/异常时绝不挂死主循环或触发 IWDG）。
const uartSpinLimit = 8000

// writeUARTBounded 对 USART1 使用有界 TXE 轮询写出；其他 UART 退回标准 Write。
func writeUARTBounded(uart *machine.UART, p []byte) {
	if uart == machine.UART1 {
		for i := 0; i < len(p); i++ {
			if !waitUSART1TXE() {
				return
			}
			stm32.USART1.DR.Set(uint32(p[i]))
		}
		return
	}
	uart.Write(p)
}

func waitUSART1TXE() bool {
	for i := 0; i < uartSpinLimit; i++ {
		if stm32.USART1.SR.HasBits(stm32.USART_SR_TXE) {
			return true
		}
	}
	return false
}
