// Command motor：最简 TB6612 直驱（不用 driver/motor、不用 OLED）。
//
// 只用 time.Sleep（不用 time.Now），LED 全程心跳，避免“假死看不出还活着”。
// PWM 1kHz、占空比 50%，降低“只抖不转”的概率。
//
// 引脚：PWMA/PB8 PWMB/PB9；AIN1/2=PB15/PB14；BIN1/2=PB13/PB12；STBY 硬件上拉。
//
//	tinygo flash -target=bluepill ./firmware/examples/motor
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
)

func main() {
	board.DisableJTAG()

	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	machine.UART1.Configure(machine.UARTConfig{BaudRate: 115200})
	put("raw motor boot")

	ain1, ain2 := machine.PB15, machine.PB14
	bin1, bin2 := machine.PB13, machine.PB12
	for _, p := range [...]machine.Pin{ain1, ain2, bin1, bin2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}

	// 阶段 0：不开电机，只闪灯 + 打串口。若这里就挂，与电机无关。
	put("phase0 led-only 2s")
	for i := 0; i < 20; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}

	pwm := &machine.TIM4
	if err := pwm.Configure(machine.PWMConfig{Period: 1_000_000}); err != nil { // 1kHz
		put("pwm configure fail")
		hangBlink(led)
	}
	chA, err := pwm.Channel(machine.PB8)
	if err != nil {
		put("pwma channel fail")
		hangBlink(led)
	}
	chB, err := pwm.Channel(machine.PB9)
	if err != nil {
		put("pwmb channel fail")
		hangBlink(led)
	}
	top := pwm.Top()
	duty := top / 2 // 50%
	put("tim4 ok 1kHz 50pct")

	coast := func() {
		ain1.Low()
		ain2.Low()
		bin1.Low()
		bin2.Low()
		pwm.Set(chA, 0)
		pwm.Set(chB, 0)
	}
	coast()

	for {
		// 正转：IN1=1 IN2=0
		put("fwd")
		ain1.High()
		ain2.Low()
		bin1.High()
		bin2.Low()
		pwm.Set(chA, duty)
		pwm.Set(chB, duty)
		heartbeat(led, 10) // 1s

		put("coast")
		coast()
		heartbeat(led, 5)

		// 反转：IN1=0 IN2=1
		put("rev")
		ain1.Low()
		ain2.High()
		bin1.Low()
		bin2.High()
		pwm.Set(chA, duty)
		pwm.Set(chB, duty)
		heartbeat(led, 10)

		put("coast")
		coast()
		heartbeat(led, 5)
	}
}

func heartbeat(led machine.Pin, tenths int) {
	for i := 0; i < tenths; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
}

func hangBlink(led machine.Pin) {
	for {
		led.Set(!led.Get())
		time.Sleep(50 * time.Millisecond)
	}
}

func put(s string) {
	machine.UART1.Write([]byte(s))
	machine.UART1.Write([]byte("\r\n"))
}
