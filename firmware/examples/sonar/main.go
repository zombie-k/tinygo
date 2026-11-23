// Command sonar 是 HC-SR04 超声测距的实机示例。
//
// 接线（PCB V2）：Trig=PB10（输出）、Echo=PB11（下拉输入，双沿中断）。
// 时序：Trigger 发 2µs 低 + 10µs 高；Echo 高电平宽度由 DWT 周期计数器测量；
// 每 60ms 触发一次，下一次读取上一次结果（exactly-once）。无效回波打印
// "no echo"，不把 0mm 当成有效距离。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/sonar_example.elf ./firmware/examples/sonar
//	tinygo flash -target=bluepill ./firmware/examples/sonar
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ultrasonic"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[sonar] boot")

	// Register 内部会启用 DWT 并挂 Echo 双沿中断；DWT 失败时 Trigger 空转。
	ultrasonic.Register(pins.Trig, pins.Echo)
	if dwt.IsEnabled() {
		demo.WriteLine("[sonar] DWT enabled")
	} else {
		demo.WriteLine("[sonar] DWT failed; no distance")
	}

	for {
		ultrasonic.Trigger()
		time.Sleep(60 * time.Millisecond)
		if mm, ok := ultrasonic.Take(); ok {
			demo.WriteKV("[sonar] mm", int(mm))
			pins.LED.Set(!pins.LED.Get())
		} else {
			demo.WriteLine("[sonar] no echo")
		}
	}
}
