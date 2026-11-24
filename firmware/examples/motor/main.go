// Command motor：用 driver/motor（TB6612）做冒烟，时序对齐已板测通过的直驱例程。
//
// 已验证直驱：1kHz、约 50% 占空比、纯 time.Sleep + LED 心跳、无 OLED。
// 本例只把「写方向脚 + TIM4」换成 motor.NewTB6612 / SetSpeed，其它不变。
//
// 安全：架起车轮。STBY 为 PCB V2 硬件上拉（HasSTBY=false）。
//
//	tinygo flash -target=bluepill ./firmware/examples/motor
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()

	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	machine.UART1.Configure(machine.UARTConfig{BaudRate: 115200})
	put("motor-lib boot")

	// 阶段 0：不开电机，只闪灯。若这里就挂，与 motor 库无关。
	put("phase0 led-only 2s")
	for i := 0; i < 20; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}

	m := motor.NewTB6612(motor.Config{
		PWM:      board.MotorPWMTimer,
		PWMA:     pins.PWMA,
		PWMB:     pins.PWMB,
		AIN1:     pins.AIN1,
		AIN2:     pins.AIN2,
		BIN1:     pins.BIN1,
		BIN2:     pins.BIN2,
		STBY:     pins.STBY,
		HasSTBY:  false,
		PeriodNs: motor.PERIOD_1KHZ, // 板测默认；20kHz 经 bisect mode1 失败
		Calib:    motor.Calib{},
	})
	m.Stop()
	put("tb6612 ok 1kHz")

	for {
		put("fwd 50")
		m.SetSpeed(50, 50)
		heartbeat(led, 10)

		put("coast")
		m.Stop()
		heartbeat(led, 5)

		put("rev -50")
		m.SetSpeed(-50, -50)
		heartbeat(led, 10)

		put("coast")
		m.Stop()
		heartbeat(led, 5)
	}
}

func heartbeat(led machine.Pin, tenths int) {
	for i := 0; i < tenths; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
}

func put(s string) {
	machine.UART1.Write([]byte(s))
	machine.UART1.Write([]byte("\r\n"))
}
