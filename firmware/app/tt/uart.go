// uart.go：唯一 UART 读 goroutine → Decoder → Mailbox；主循环只 Pop。
package main

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

// uartReceiverTask 是唯一的 UART 读者，也是邮箱的唯一生产者。它只做
// Decoder.Feed 与 Mailbox.Push：不碰硬件、不写 UART、不读控制状态，从而
// 与主循环没有共享可变状态。没有字节时睡 1ms，避免忙等。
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
