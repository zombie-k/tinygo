// Command motor：最简 TB6612 实机测试（不经过 firmware/driver/motor）。
//
// 直接操作：
//   - 方向脚 GPIO：AIN1/AIN2=PB15/PB14，BIN1/BIN2=PB13/PB12
//   - PWM：TIM4 → PB8/PB9，周期 50µs（约 20kHz）
//   - STBY：PCB V2 硬件上拉，本例不碰 PB0
//
// 无 OLED、无 motor 包。LED 心跳 + UART 阶段日志，方便判断复位/卡死。
// 必须架起车轮。
//
//	tinygo flash -target=bluepill ./firmware/examples/motor
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
)

// 引脚与 board.Akeman 电机脚一致，写死便于对照原理图。
var (
	ain1 = machine.PB15
	ain2 = machine.PB14
	bin1 = machine.PB13
	bin2 = machine.PB12
	pwma = machine.PB8
	pwmb = machine.PB9
	led  = machine.LED
	uart = machine.UART1
)

func main() {
	board.DisableJTAG()

	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	puts("[motor-raw] boot; LIFT WHEELS; no motor pkg")

	// 方向脚默认滑行（全低）。
	for _, p := range [...]machine.Pin{ain1, ain2, bin1, bin2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}

	pwm := machine.TIM4
	if err := pwm.Configure(machine.PWMConfig{Period: 50_000}); err != nil { // 20kHz
		puts("[motor-raw] PWM configure FAIL")
		panicBlink()
	}
	chA, err := pwm.Channel(pwma)
	if err != nil {
		puts("[motor-raw] PWMA channel FAIL")
		panicBlink()
	}
	chB, err := pwm.Channel(pwmb)
	if err != nil {
		puts("[motor-raw] PWMB channel FAIL")
		panicBlink()
	}
	top := pwm.Top()
	puts("[motor-raw] TIM4 OK")

	coast(pwm, chA, chB)
	sleepBlink(1000)

	for n := 1; ; n++ {
		puts("[motor-raw] cycle")
		_ = n

		// 双轮正转：IN1=1 IN2=0，占空比约 20%
		puts("[motor-raw] FWD 20%")
		setDir(true, false, true, false)
		pwm.Set(chA, top/5)
		pwm.Set(chB, top/5)
		sleepBlink(800)

		puts("[motor-raw] coast")
		coast(pwm, chA, chB)
		sleepBlink(500)

		// 双轮反转：IN1=0 IN2=1，占空比约 20%
		puts("[motor-raw] REV 20%")
		setDir(false, true, false, true)
		pwm.Set(chA, top/5)
		pwm.Set(chB, top/5)
		sleepBlink(800)

		puts("[motor-raw] brake")
		// 短路刹车：IN1=IN2=1，PWM=0
		setDir(true, true, true, true)
		pwm.Set(chA, 0)
		pwm.Set(chB, 0)
		sleepBlink(500)

		coast(pwm, chA, chB)
		sleepBlink(500)
	}
}

func setDir(a1, a2, b1, b2 bool) {
	writePin(ain1, a1)
	writePin(ain2, a2)
	writePin(bin1, b1)
	writePin(bin2, b2)
}

func writePin(p machine.Pin, high bool) {
	if high {
		p.High()
	} else {
		p.Low()
	}
}

func coast(pwm machine.TIM, chA, chB uint8) {
	setDir(false, false, false, false)
	pwm.Set(chA, 0)
	pwm.Set(chB, 0)
}

func sleepBlink(ms int) {
	deadline := time.Now().Add(time.Duration(ms) * time.Millisecond)
	for time.Now().Before(deadline) {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	led.Low()
}

func panicBlink() {
	for {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
}

func puts(s string) {
	uart.Write([]byte(s))
	uart.Write([]byte("\r\n"))
}
