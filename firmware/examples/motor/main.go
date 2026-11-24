// Command motor 是 TB6612FNG 双电机驱动的实机示例。
//
// 接线（PCB V2）：PWMA/PWMB=PB8/PB9（TIM4），AIN1/AIN2=PB15/PB14，
// BIN1/BIN2=PB13/PB12；STBY 默认硬件上拉（HasSTBY=false）。
//
// 重要：TinyGo 默认也用 TIM4 做 time.Sleep 节拍。本板电机占用 TIM4，
// 必须先执行 scripts/patch-tinygo-f103-tick.sh（节拍改到 TIM1），否则
// Sleep 会明显偏短或异常。详见 docs/motor-calibration.md。
//
// 安全：本示例会直接驱动电机！首次运行必须把车轮架离地面。
//
//	tinygo flash -target=bluepill ./firmware/examples/motor
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[motor] boot; LIFT WHEELS BEFORE TEST")
	demo.WriteLine("[motor] TB6612 TIM4 PWM; need tick on TIM1")

	m := motor.NewTB6612(motor.Config{
		PWM:      board.MotorPWMTimer,
		PWMA:     pins.PWMA,
		PWMB:     pins.PWMB,
		AIN1:     pins.AIN1,
		AIN2:     pins.AIN2,
		BIN1:     pins.BIN1,
		BIN2:     pins.BIN2,
		STBY:     pins.STBY,
		HasSTBY:  false, // PCB V2 默认把 STBY 硬件上拉到 3.3V
		PeriodNs: motor.PERIOD_20KHZ,
		// 先用全 false 看方向；标定步骤见 docs/motor-calibration.md。
		Calib: motor.Calib{},
	})
	m.Stop()
	time.Sleep(time.Second)

	for {
		for _, speed := range []int16{20, 40, 60} {
			demo.WriteKV("[motor] forward", int(speed))
			m.SetSpeed(speed, speed)
			pins.LED.High()
			time.Sleep(800 * time.Millisecond)
		}

		demo.WriteLine("[motor] coast/stop")
		m.Stop()
		pins.LED.Low()
		time.Sleep(600 * time.Millisecond)

		demo.WriteLine("[motor] reverse -40")
		m.SetSpeed(-40, -40)
		pins.LED.High()
		time.Sleep(time.Second)

		demo.WriteLine("[motor] brake 1s")
		m.Brake()
		pins.LED.Low()
		time.Sleep(time.Second)
	}
}
