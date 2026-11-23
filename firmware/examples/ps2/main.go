// Command ps2 是 PS2 手柄（接收器四线串行）的实机示例。
//
// 接线（PCB V2）：CLK=PA5、SEL/ATT=PA4、CMD=PA3、DAT=PA2（DAT 上拉）。
// 时序：ReadGamepadFast 只发一次 0x42；失败不重试、不重配。上电先
// ConfigGamepad 完成握手并切模拟模式。示例每 100ms 打印按键/摇杆，
// 读失败时打印一次错误并继续，不阻塞主循环。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/ps2_example.elf ./firmware/examples/ps2
//	tinygo flash -target=bluepill ./firmware/examples/ps2
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[ps2] boot")

	if dwt.Enable() {
		demo.WriteLine("[ps2] DWT enabled")
	} else {
		demo.WriteLine("[ps2] DWT failed; PS2 timing unreliable")
	}

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	for pad.ConfigGamepad(false, false) != 0 {
		demo.WriteLine("[ps2] config failed; retry in 1s (check 3.3V/wiring)")
		time.Sleep(time.Second)
	}
	demo.WriteLine("[ps2] config ok; controller type:")
	demo.WriteLine(pad.GetControllerType())

	buttons := []uint16{
		ps2.PSB_SELECT, ps2.PSB_START, ps2.PSB_L1, ps2.PSB_R1,
		ps2.PSB_TRIANGLE, ps2.PSB_CIRCLE, ps2.PSB_CROSS, ps2.PSB_SQUARE,
	}
	for {
		if !pad.ReadGamepadFast() {
			demo.WriteLine("[ps2] read failed (kept previous state)")
			pins.LED.Set(!pins.LED.Get())
			demo.SleepMS(100)
			continue
		}
		var bits [8]bool
		for i, mask := range buttons {
			bits[i] = pad.Button(mask)
		}
		demo.WriteBits("btn", bits[:])
		demo.WriteKV("LX", int(pad.GetStick(ps2.PSS_LX)))
		demo.WriteKV("LY", int(pad.GetStick(ps2.PSS_LY)))
		demo.WriteKV("RX", int(pad.GetStick(ps2.PSS_RX)))
		demo.WriteKV("RY", int(pad.GetStick(ps2.PSS_RY)))
		demo.SleepMS(100)
	}
}
