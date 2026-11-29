//go:build tinygo && !(stm32 && stm32f103)

package apprun

import "machine"

func writeUARTBounded(uart *machine.UART, p []byte) {
	uart.Write(p)
}
