//go:build tinygo

// Command ps2 是 PS2 无线手柄握手与 50ms 非阻塞快读带板冒烟示例（LY/RY 前推为正）。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.PCB
	board.DisableJTAG()

	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	dwt.Enable()

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	_, _ = pins.UART.Write([]byte("[smoke/ps2] scanning controller...\r\n"))
	for pad.ConfigGamepad(false, false) != 0 {
		pins.LED.Set(!pins.LED.Get())
		time.Sleep(400 * time.Millisecond)
	}
	_, _ = pins.UART.Write([]byte("[smoke/ps2] connected\r\n"))

	var buf [64]byte
	for tick := uint32(0); ; tick++ {
		ok := pad.ReadGamepadFast()
		if tick%10 == 0 {
			line := append(buf[:0], "[smoke/ps2] ok="...)
			if ok {
				line = append(line, '1')
			} else {
				line = append(line, '0')
			}
			line = append(line, " LX="...)
			line = textfmt.AppendInt32(line, int32(pad.GetStick(ps2.PSS_LX)))
			line = append(line, " LY="...)
			line = textfmt.AppendInt32(line, int32(-pad.GetStick(ps2.PSS_LY)))
			line = append(line, " RX="...)
			line = textfmt.AppendInt32(line, int32(pad.GetStick(ps2.PSS_RX)))
			line = append(line, " RY="...)
			line = textfmt.AppendInt32(line, int32(-pad.GetStick(ps2.PSS_RY)))
			line = append(line, '\r', '\n')
			_, _ = pins.UART.Write(line)
			pins.LED.Set(!pins.LED.Get())
		}
		time.Sleep(50 * time.Millisecond)
	}
}
