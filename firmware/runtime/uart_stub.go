//go:build tinygo && !(stm32 && stm32f103)

package runtime

import (
	"machine"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

func InitUART1NonBlocking(uart *machine.UART) {}

func ServiceUART1TX() {}

func WriteBytesNonBlocking(uart *machine.UART, p []byte) {
	if uart == nil || len(p) == 0 {
		return
	}
	_, _ = uart.Write(p)
}

func DrainUART1RX(uart *machine.UART, dec *protocol.Decoder, mb *protocol.Mailbox) {
	if uart == nil {
		return
	}
	for budget := 0; budget < 128 && uart.Buffered() > 0; budget++ {
		b, err := uart.ReadByte()
		if err != nil {
			break
		}
		if f, ok := dec.Feed(b); ok {
			mb.Push(f)
		}
	}
}

func WriteFrame(uart *machine.UART, f protocol.Frame) {
	if uart == nil {
		return
	}
	var buf [protocol.MAX_FRAME]byte
	if n := protocol.Encode(f, buf[:]); n > 0 {
		_, _ = uart.Write(buf[:n])
	}
}
