//go:build tinygo

// Command sonar 是 HC-SR04 EXTI+DWT 非阻塞测距 + 3 点中值滤波带板冒烟示例。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/firmware/runtime"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.PCB
	board.DisableJTAG()

	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

	var (
		flt   runtime.SonarFilter
		nowMs uint32
		buf   [64]byte
	)
	flt.MaxGapMs = 300
	_, _ = pins.UART.Write([]byte("[smoke/sonar] EXTI+DWT 60ms ranging ready\r\n"))

	for tick := uint32(0); ; tick++ {
		if mm := sonar.TryRead(); mm >= 0 {
			flt.Push(mm, nowMs)
		}
		sonar.Trigger()

		if tick%5 == 0 {
			mm, ok := flt.Reading(nowMs, 300)
			line := append(buf[:0], "[smoke/sonar] mm="...)
			if ok {
				line = textfmt.AppendInt32(line, mm)
			} else {
				line = append(line, "--"...)
			}
			line = append(line, '\r', '\n')
			_, _ = pins.UART.Write(line)
			pins.LED.Set(!pins.LED.Get())
		}
		time.Sleep(60 * time.Millisecond)
		nowMs += 60
	}
}
