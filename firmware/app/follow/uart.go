//go:build tinygo

package main

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

// uartReceiverTask 是唯一的 UART 读者。它只解码和入队，不写串口，也不碰电机。
func uartReceiverTask(mailbox *protocol.Mailbox) {
	decoder := protocol.NewDecoder()
	for {
		if uart.Buffered() == 0 {
			time.Sleep(time.Millisecond)
			continue
		}
		b, err := uart.ReadByte()
		if err != nil {
			time.Sleep(time.Millisecond)
			continue
		}
		if f, ok := decoder.Feed(b); ok {
			mailbox.Push(f)
		}
	}
}

func writeFrame(f protocol.Frame) {
	var buf [protocol.MAX_FRAME]byte
	if n := protocol.Encode(f, buf[:]); n > 0 {
		uart.Write(buf[:n])
	}
}
