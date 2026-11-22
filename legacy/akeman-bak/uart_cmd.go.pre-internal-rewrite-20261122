package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"sync/atomic"
	"time"
)

// UART 舵机命令入队：RX 任务只写队列，主环 drain 后经 i2cbus 应用，避免与控制环竞态。

type servoCmd struct {
	channel uint8
	angle   uint16
	valid   uint32 // 0/1 atomic
}

var pendingServo servoCmd

func uartReceiverTask() {
	parser := ioctrl.NewParser()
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
		ok, pkt := parser.Feed(b)
		if !ok {
			continue
		}
		led.Low()
		if pkt.Type == ioctrl.DevServo && pkt.Cmd == ioctrl.ServoCmdSetAngle {
			ch := binary.BigEndian.Uint32(pkt.Payload[0:4])
			ang := binary.BigEndian.Uint16(pkt.Payload[4:6])
			pendingServo.channel = uint8(ch)
			pendingServo.angle = ang
			atomic.StoreUint32(&pendingServo.valid, 1)
		}
		led.High()
	}
}

func drainUARTCommands() {
	if atomic.SwapUint32(&pendingServo.valid, 0) == 0 {
		return
	}
	ch := pendingServo.channel
	ang := int(pendingServo.angle)
	i2cbus.RunControl(func() {
		servoCtl.SetAngle(ch, ang)
	})
}
