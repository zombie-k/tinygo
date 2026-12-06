// Command encoder 是增量编码器的实机示例/标定工具。
//
// 接线（PCB V2）：左轮 TIM3 PA6/PA7，右轮 TIM2 PA1/PA0；4 倍频正交解码。
// 每 50ms 打印一次原始增量（4 倍频边沿数）与换算的 counts/s。把车架起，
// 开环满速直行 50ms 的增量就是 `Speed.MaxPulsesL/R` 的实车标定值；手推
// 前进时两轮计数应同号，反号时把对应 `EncoderSign` 改成 -1。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/encoder_example.elf ./firmware/examples/encoder
//	tinygo flash -target=bluepill ./firmware/examples/encoder
package main

import (
	"machine"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[encoder] boot; 50ms delta / counts/s")

	left := encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
	right := encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
	// 首个增量包含构造前的计数，丢弃一次以对齐窗口。
	left.Get()
	right.Get()

	for {
		dl := left.Get()
		dr := right.Get()
		demo.WriteKV("[encoder] dL", int(dl))
		demo.WriteKV("[encoder] dR", int(dr))
		// counts/s = 50ms 增量 × 20；示例直接打印，便于记录 MaxPulses。
		demo.WriteKV("[encoder] cpsL", int(dl*20))
		demo.WriteKV("[encoder] cpsR", int(dr*20))
		pins.LED.Set(!pins.LED.Get())
		demo.SleepMS(50)
	}
}
