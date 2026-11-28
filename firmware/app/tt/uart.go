// uart.go：委托 apprun.UARTReceiverTask 运行唯一 UART 读 goroutine。
package main

import (
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func uartReceiverTask(mailbox *protocol.Mailbox) {
	apprun.UARTReceiverTask(uart, mailbox)
}
