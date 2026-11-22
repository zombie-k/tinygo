package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/legacy/sensor/motor"
)

// 定义引脚
var (
	// PWM 引脚 (ENA, ENB)
	enA = machine.PB8
	enB = machine.PB9

	// 方向引脚
	in1 = machine.PA2
	in2 = machine.PA3
	in3 = machine.PA4
	in4 = machine.PA5

	_led = machine.PC13
)

func main() {
	//enA.Configure(machine.PinConfig{Mode: machine.PinOutput})
	//enB.Configure(machine.PinConfig{Mode: machine.PinOutput})
	//in1.Configure(machine.PinConfig{Mode: machine.PinOutput})
	//in2.Configure(machine.PinConfig{Mode: machine.PinOutput})
	//in3.Configure(machine.PinConfig{Mode: machine.PinOutput})
	//in4.Configure(machine.PinConfig{Mode: machine.PinOutput})

	// 1. 初始化 LED
	_led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	_led.High() // 灭

	// 2. 初始化电机 (使用 TIM2)
	// 确保 PA0 接 ENA, PA1 接 ENB
	// 确保 PA2-PA5 接 IN1-IN4
	motors := motor.NewL298N(machine.TIM4, enA, enB, in1, in2, in3, in4)

	// 3. 闪烁 5 次提示开始
	for i := 0; i < 5; i++ {
		_led.Low()
		time.Sleep(100 * time.Millisecond)
		_led.High()
		time.Sleep(100 * time.Millisecond)
	}

	for {
		// --- 阶段 A: 全速前进 (Speed 100) ---
		_led.Low() // 亮灯表示正在动作
		motors.SetSpeed(0, 40)
		time.Sleep(2 * time.Second)
		_led.High()
		motors.Stop()
		time.Sleep(2 * time.Second)
	}
}
