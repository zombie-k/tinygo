// Command sonar 是 HC-SR04 超声测距的实机示例。
//
// 接线（PCB V2）：Trig=PB10（输出）、Echo=PB11（下拉输入，双沿中断）。
// 时序：本例用 Measure 同步阻塞测距（Trigger + 等回波，默认 30ms 超时）；
// 车上主循环仍用非阻塞 Trigger/Take。无效回波打印 "no echo"。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/sonar_example.elf ./firmware/examples/sonar
//	tinygo flash -target=bluepill ./firmware/examples/sonar
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/drivers/ultrasonic"
	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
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
		if mm, ok := ultrasonic.Measure(0); ok { // 0 → DEFAULT_MEASURE_TIMEOUT_NS
			demo.WriteKV("[sonar] mm", int(mm))
			pins.LED.Set(!pins.LED.Get())
		} else {
			demo.WriteLine("[sonar] no echo")
		}
		// 模块建议触发间隔 ≥60ms，阻塞测距结束后再歇一会儿。
		time.Sleep(60 * time.Millisecond)
	}
}
