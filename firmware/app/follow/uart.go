//go:build tinygo

package main

import (
	"device/stm32"
	"time"

	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// USART1 与 HC-05 共用。协议帧用有界发送（只等 TXE、不等 TC），避免背压挂死主循环。

const uartSpinLimit = 8000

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

func writeTelemetryFrame(f protocol.Frame) {
	writeFrame(f)
}

func writeReplyFrame(f protocol.Frame) {
	writeFrame(f)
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

func writeFrame(f protocol.Frame) {
	var buf [protocol.MAX_FRAME]byte
	n := protocol.Encode(f, buf[:])
	if n <= 0 {
		return
	}
	uartWriteBounded(buf[:n])
}

func uartWriteBounded(p []byte) {
	for i := 0; i < len(p); i++ {
		if !uartWaitTXE() {
			return
		}
		stm32.USART1.DR.Set(uint32(p[i]))
	}
}

func uartWaitTXE() bool {
	for i := 0; i < uartSpinLimit; i++ {
		if stm32.USART1.SR.HasBits(stm32.USART_SR_TXE) {
			return true
		}
	}
	return false
}