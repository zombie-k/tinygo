// Command motor_l298n 是 L298N 双电机驱动的实机示例。
//
// 引脚请按你的接线改下面 NewL298N 参数。本示例默认沿用 PCB V2 的电机脚位
// 映射（ENA/ENB=PWMA/PWMB，IN1..4=AIN/BIN），方便同一块板换驱动芯片试验。
//
// 安全：本示例会直接驱动电机！首次运行必须把车轮架离地面。
// PWM 默认 1 kHz；模块跟不上可改 PeriodNs: motor.PERIOD_100HZ。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/motor_l298n.elf ./firmware/examples/motor_l298n
//	tinygo flash -target=bluepill ./firmware/examples/motor_l298n
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/drivers/motor"
	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[motor_l298n] boot; LIFT WHEELS BEFORE TEST")
	demo.WriteLine("[motor_l298n] L298N 1kHz, Stop=coast, Brake=short")

	m := motor.NewL298N(motor.L298NConfig{
		PWM:      board.MotorPWMTimer,
		ENA:      pins.PWMA,
		ENB:      pins.PWMB,
		IN1:      pins.AIN1,
		IN2:      pins.AIN2,
		IN3:      pins.BIN1,
		IN4:      pins.BIN2,
		PeriodNs: motor.PERIOD_1KHZ,
		Calib:    motor.Calib{},
	})
	m.Stop()
	time.Sleep(time.Second)

	for {
		for _, speed := range []int16{20, 40, 60} {
			demo.WriteKV("[motor_l298n] forward", int(speed))
			m.SetSpeed(speed, speed)
			pins.LED.High()
			time.Sleep(800 * time.Millisecond)
		}

		demo.WriteLine("[motor_l298n] coast/stop")
		m.Stop()
		pins.LED.Low()
		time.Sleep(600 * time.Millisecond)

		demo.WriteLine("[motor_l298n] reverse -40")
		m.SetSpeed(-40, -40)
		pins.LED.High()
		time.Sleep(time.Second)

		demo.WriteLine("[motor_l298n] brake 1s")
		m.Brake()
		pins.LED.Low()
		time.Sleep(time.Second)
	}
}
