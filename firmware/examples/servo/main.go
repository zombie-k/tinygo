// Command servo 是 PCA9685 舵机（转向 ch0 / 声呐云台 ch1）的实机示例。
//
// 接线（PCB V2）：I2C1 SCL=PB6、SDA=PB7，PCA9685 地址 0x40，50Hz。
// ch0 驱动前轮转向（仅 AkeMan），ch1 驱动 HC-SR04 云台（两车）。
// 安全：首次运行必须确认连杆/机械端点，避免舵机顶死发热；示例只在
// 90°/60°/120°（ch0）与 45°/90°/135°（ch1）间缓慢切换。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/servo_example.elf ./firmware/examples/servo
//	tinygo flash -target=bluepill ./firmware/examples/servo
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
	"tinygo.org/x/drivers/pca9685"
)

const (
	steeringChannel uint8 = 0 // AkeMan ch0
	sonarChannel    uint8 = 1 // 两车 ch1
)

func main() {
	pins := board.Akeman // Arcade 用 board.Arcade，ch0 不安装
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[servo] boot; verify linkage/endpoints")

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	pca := pca9685.New(machine.I2C1, 0x40)
	pca.Configure(pca9685.PWMConfig{Period: servo.PeriodNs})
	ctrl := servo.New(&pca)

	// 先把两路放到安全中位，再开始缓慢摆动。
	ctrl.SetAngle(steeringChannel, 90)
	ctrl.SetAngle(sonarChannel, 90)
	time.Sleep(time.Second)

	for {
		for _, angle := range []int{60, 90, 120} {
			demo.WriteKV("[servo] ch0 angle", angle)
			ctrl.SetAngle(steeringChannel, angle)
			time.Sleep(700 * time.Millisecond)
		}
		for _, angle := range []int{45, 90, 135} {
			demo.WriteKV("[servo] ch1 angle", angle)
			ctrl.SetAngle(sonarChannel, angle)
			time.Sleep(700 * time.Millisecond)
		}
	}
}
