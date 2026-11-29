//go:build tinygo

package main

import (
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// USART1 与 HC-05 / 树莓派共用。接收与有界 TXE 写出均委托 apprun。
func uartReceiverTask(mailbox *protocol.Mailbox) {
	apprun.UARTReceiverTask(uart, mailbox)
}

func writeTelemetryFrame(f protocol.Frame) {
	apprun.WriteFrame(uart, f)
}

func writeReplyFrame(f protocol.Frame) {
	apprun.WriteFrame(uart, f)
}

func flushReplies(b *comm.Batch) {
	if b == nil {
		return
	}
	for i := 0; i < b.ReplyN; i++ {
		if b.Replies[i].Valid {
			writeReplyFrame(b.Replies[i].Frame)
		}
	}
}
