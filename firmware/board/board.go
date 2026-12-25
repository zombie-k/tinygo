//go:build tinygo

// Package board 是 STM32F103C8T6 自研 PCB 引脚、定时器与 PCA9685 舵机通道的唯一真相源。
//
// 定时器归属（F103C8 共 TIM1–TIM4，严禁重复占用）：
//
//	TIM1  TinyGo 系统节拍（time.Sleep/Now）——须执行 scripts/patch-tinygo-f103-tick.sh
//	TIM2  左轮硬件正交编码器（PA0/PA1）
//	TIM3  右轮硬件正交编码器（PA6/PA7）
//	TIM4  TB6612 双路电机 PWM（PB8/PB9，20 kHz）
//
// 舵机经 I2C1 PCA9685（0x40），超声与 PS2 经 DWT CYCCNT，均不占用 TIM。
// 安全边界：Tracking1..3 占用 JTAG 引脚（PA15/PB3/PB4），启动及 TIM4 初始化后必须调用 DisableJTAG。
package board

import "machine"

// Pins 是自研 PCB 的板级引脚与舵机通道映射；启动阶段只读。
type Pins struct {
	UART *machine.UART // USART1（TX=PA9, RX=PA10, 115200 8N1）
	LED  machine.Pin   // Blue Pill 板载 LED（PC13，低电平点亮）

	// TB6612FNG 双路 H 桥电机（PWMA/PWMB 挂 TIM4）
	PWMA, PWMB machine.Pin
	AIN1, AIN2 machine.Pin
	BIN1, BIN2 machine.Pin
	STBY       machine.Pin // PCB V2 硬件上拉 3.3V，仅 HasSTBY=true 时驱动

	// 硬件正交编码器（定时器号与固定复用引脚成对维护）
	EncLTimer    int
	EncLA, EncLB machine.Pin
	EncRTimer    int
	EncRA, EncRB machine.Pin

	// HC-SR04 超声测距（EXTI + DWT）
	Trig, Echo machine.Pin

	// 前向红外避障开关（低有效，上拉输入）
	IRLeft, IRRight machine.Pin

	// PS2 手柄四线软 SPI（CLK/SEL/CMD/DAT）
	PS2CLK, PS2SEL, PS2CMD, PS2DAT machine.Pin

	// 5 路反射式循迹传感器（低有效，上拉输入；Tracking1..3 需 DisableJTAG）
	Tracking1, Tracking2, Tracking3, Tracking4, Tracking5 machine.Pin

	// I2C1 共享总线（400 kHz）：OLED(0x3C) / PCA9685(0x40) / MPU6050(0x68)
	I2CSCL, I2CSDA machine.Pin

	// PCA9685 舵机通道（唯一真相源）：ch0 转向 / ch1 声呐 / ch2 云台 Yaw / ch3 云台 Pitch
	SteerServoChan  uint8
	SonarServoChan  uint8
	GimbalYawChan   uint8
	GimbalPitchChan uint8
}

// PCB 是全车共用的唯一板级引脚与通道表。
var PCB = Pins{
	UART: machine.UART1,
	LED:  machine.LED,

	PWMA: machine.PB8,
	PWMB: machine.PB9,
	AIN1: machine.PB14,
	AIN2: machine.PB15,
	BIN1: machine.PB13,
	BIN2: machine.PB12,
	STBY: machine.PB0,

	EncLTimer: 2,
	EncLA:     machine.PA0,
	EncLB:     machine.PA1,

	EncRTimer: 3,
	EncRA:     machine.PA6,
	EncRB:     machine.PA7,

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

	SteerServoChan:  0,
	SonarServoChan:  1,
	GimbalYawChan:   2,
	GimbalPitchChan: 3,
}

// MotorPWMTimer 是双车电机 PWM 使用的定时器指针（&TIM4，对应 PB8/PB9）。
// 注意：TIM4.Channel 会读写只写位域 AFIO_MAPR.SWJ_CFG，构造 TB6612 后必须再次调用 DisableJTAG。
var MotorPWMTimer = &machine.TIM4
