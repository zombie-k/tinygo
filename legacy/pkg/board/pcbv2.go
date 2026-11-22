// Package board 描述 STM32F103C8T6 PCB V2 小车引脚布局。
// 正式固件入口：app/stm32/akeman、app/stm32/arcade。
package board

import "machine"

// Pins PCB V2 板级引脚。两车大部分相同；差异字段见 Akeman / Arcade。
type Pins struct {
	UART *machine.UART
	LED  machine.Pin

	// L298N / TB6612 类双路电机（TIM4 PWM: PB8/PB9）
	PWMA, PWMB machine.Pin
	AIN1, AIN2 machine.Pin
	BIN1, BIN2 machine.Pin

	// 码盘红外光耦
	EncLA, EncLB machine.Pin
	EncRA, EncRB machine.Pin

	// HC-SR04
	Trig, Echo machine.Pin

	// 红外避障
	IRLeft, IRRight machine.Pin

	// PS2
	PS2CLK, PS2SEL, PS2CMD, PS2DAT machine.Pin

	// 5 路循迹；Tracking5 在两车上不同
	Tracking1, Tracking2, Tracking3, Tracking4, Tracking5 machine.Pin

	// I2C1：OLED / PCA9685 /（AkeMan）MPU6050
	I2CSCL, I2CSDA machine.Pin
}

// Akeman AkeMan 车引脚（tracking5=PC1，功能完整车）。
var Akeman = Pins{
	UART: machine.UART1,
	LED:  machine.LED,

	PWMA: machine.PB8,
	PWMB: machine.PB9,
	AIN1: machine.PB15,
	AIN2: machine.PB14,
	BIN1: machine.PB13,
	BIN2: machine.PB12,

	EncLA: machine.PA6,
	EncLB: machine.PA7,
	EncRA: machine.PA1,
	EncRB: machine.PA0,

	Trig: machine.PB10,
	Echo: machine.PB11,

	IRLeft:  machine.PC15,
	IRRight: machine.PB1,

	PS2CLK: machine.PA5,
	PS2SEL: machine.PA4,
	PS2CMD: machine.PA3,
	PS2DAT: machine.PA2,

	Tracking1: machine.PA15,
	Tracking2: machine.PB3,
	Tracking3: machine.PB4,
	Tracking4: machine.PB5,
	Tracking5: machine.PC1,

	I2CSCL: machine.PB6,
	I2CSDA: machine.PB7,
}

// Arcade Arcade 车引脚（tracking5=PC14）。
var Arcade = Pins{
	UART: machine.UART1,
	LED:  machine.LED,

	PWMA: machine.PB8,
	PWMB: machine.PB9,
	AIN1: machine.PB15,
	AIN2: machine.PB14,
	BIN1: machine.PB13,
	BIN2: machine.PB12,

	EncLA: machine.PA6,
	EncLB: machine.PA7,
	EncRA: machine.PA1,
	EncRB: machine.PA0,

	Trig: machine.PB10,
	Echo: machine.PB11,

	IRLeft:  machine.PC15,
	IRRight: machine.PB1,

	PS2CLK: machine.PA5,
	PS2SEL: machine.PA4,
	PS2CMD: machine.PA3,
	PS2DAT: machine.PA2,

	Tracking1: machine.PA15,
	Tracking2: machine.PB3,
	Tracking3: machine.PB4,
	Tracking4: machine.PB5,
	Tracking5: machine.PC14,

	I2CSCL: machine.PB6,
	I2CSDA: machine.PB7,
}

// MotorPWMTimer 双车电机 PWM 使用的定时器。
var MotorPWMTimer = machine.TIM4
