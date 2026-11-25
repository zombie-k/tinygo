// Command sonar 是 HC-SR04 超声测距的实机示例。
//
// 接线（PCB V2）：Trig=PB10（输出）、Echo=PB11（下拉输入）。
// 时序：本例用 Read 阻塞测距（发 Trig + 轮询 Echo，默认 30ms 超时）；
// 车上主循环仍用非阻塞 Trigger/TryRead。无效回波打印 "no echo"。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/sonar_example.elf ./firmware/examples/sonar
//	tinygo flash -target=bluepill ./firmware/examples/sonar
package main

import (
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[sonar] boot")

	// Register 只配引脚+DWT；本例用 Read 轮询，不挂 Echo 中断。
	sonar.Register(pins.Trig, pins.Echo)
	if dwt.IsEnabled() {
		demo.WriteLine("[sonar] DWT enabled")
	} else {
		demo.WriteLine("[sonar] DWT failed; no distance")
	}

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	disp := oled.New(i2c, 0x3C)
	disp.Init()

	disp.Clear()
	disp.ShowLine(0, "[Sonar]")
	disp.Flush()
	count := 0

	for {
		disp.Clear()
		disp.ShowLine(1, "[sonar] counter: "+itoa(int(count)))
		disp.Flush()
		count++
		if mm := sonar.Read(); mm >= 0 {
			disp.ShowLine(1, "[sonar] mm"+itoa(int(mm)))
			//demo.WriteKV("[sonar] mm", int(mm))
			pins.LED.Set(!pins.LED.Get())
		} else {
			demo.WriteLine("[sonar] no echo")
			disp.ShowLine(1, "[sonar] no echo")
		}
		disp.Flush()
		// 模块建议触发间隔 ≥60ms，阻塞测距结束后再歇一会儿。
		time.Sleep(60 * time.Millisecond)
	}
}

func show(disp *oled.Device, a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
}
func itoa(v int) string {
	return textfmt.Itoa(v)
}
