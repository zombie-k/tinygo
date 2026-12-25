//go:build tinygo

// Command motor 是 TB6612FNG 20 kHz 双电机带板冒烟示例（安全提示：首次运行必须架起车轮！）。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.PCB
	board.DisableJTAG()

	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()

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
		PeriodNs: motor.PERIOD_20KHZ,
		Calib:    motor.Calib{InvertLeft: true},
	})
	m.Stop()
	// 强制红线：TIM4 初始化后二次关闭 JTAG 保护 PA15/PB3/PB4 循迹脚。
	board.DisableJTAG()

	_, _ = pins.UART.Write([]byte("[smoke/motor] TB6612 20kHz ready (LIFT WHEELS!)\r\n"))

	steps := [4]struct {
		name string
		l, r int16
		brk  bool
	}{
		{"forward 30%", 30, 30, false},
		{"brake", 0, 0, true},
		{"reverse -30%", -30, -30, false},
		{"coast stop", 0, 0, false},
	}

	var buf [64]byte
	for cycle := uint32(0); ; cycle++ {
		st := steps[cycle&3]
		if st.brk {
			m.Brake()
		} else {
			m.SetSpeed(st.l, st.r)
		}
		line := append(buf[:0], "[smoke/motor] #"...)
		line = textfmt.AppendUint32(line, cycle)
		line = append(line, ' ')
		line = append(line, st.name...)
		line = append(line, '\r', '\n')
		_, _ = pins.UART.Write(line)
		pins.LED.Set(!pins.LED.Get())
		time.Sleep(1200 * time.Millisecond)
	}
}
