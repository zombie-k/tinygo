// Command tracking 是五路循迹传感器的实机示例。
//
// 接线（PCB V2）：T1..T5=PA15/PB3/PB4/PB5/PC1（AkeMan）或 PC14（Arcade）。
// T1..T3 是 JTAG 引脚，main 开头必须 board.DisableJTAG()，否则永远读不到。
// 传感器低有效：压黑线时原始电平为 0；示例同时打印 raw（引脚电平）与
// line（取反后的逻辑值，1=压线），便于核对极性和线序。
//
// 构建/烧录（Arcade 请把 pins 换成 board.Arcade）：
//
//	tinygo build -target=bluepill -size short -o /tmp/tracking_example.elf ./firmware/examples/tracking
//	tinygo flash -target=bluepill ./firmware/examples/tracking
package main

import (
	"machine"

	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tracking"
)

func main() {
	pins := board.Akeman // Arcade 用 board.Arcade（仅 T5 不同）
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[tracking] boot; low-active sensors")

	tracker := tracking.NewTracker(
		pins.Tracking1, pins.Tracking2, pins.Tracking3,
		pins.Tracking4, pins.Tracking5,
	)
	var rawBits, lineBits [5]bool
	for {
		raw := tracker.Read()
		for i := range raw {
			rawBits[i] = raw[i]
			lineBits[i] = !raw[i] // 低有效：压线=0，逻辑 true=压线
		}
		demo.WriteBits("[tracking] raw ", rawBits[:])
		demo.WriteBits("[tracking] line", lineBits[:])
		demo.SleepMS(50)
	}
}
