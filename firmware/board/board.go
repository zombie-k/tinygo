//go:build tinygo

// Package board 是 STM32F103C8T6 自研 PCB 引脚与舵机通道布局的唯一真相来源。
// 数据流：firmware/app/{akeman,arcade} 启动时选取 board.PCB，交给硬件驱动；
// 驱动层不硬编码引脚号与 PCA9685 通道号。全车共用同一块自研 PCB（Tracking5=PC14）。
//
// 定时器所有权（F103C8 仅 TIM1–TIM4，各只能有一个主人）：
//
//	TIM1  TinyGo 系统节拍（time.Sleep/Now）——须 scripts/patch-tinygo-f103-tick.sh
//	TIM2  左编码器（PA0/PA1）
//	TIM3  右编码器（PA6/PA7）
//	TIM4  电机 PWM（PB8/PB9，默认 20kHz）
//
// 官方 TinyGo 默认节拍在 TIM4，会与电机冲突；补丁后节拍在 TIM1。
// 工程内禁止再 NewHardwareEncoder(1,…) 或 machine.TIM1.Configure（会毁掉 Sleep）。
// 舵机走 PCA9685（I2C），超声/PS2 走 DWT，都不占 TIM。
// I2C1=400kHz；Pins 初始化后只读。安全边界：PA15/PB3/PB4 作 Tracking1..3
// 前必须 DisableJTAG；I2C1 是 OLED/PCA9685/MPU6050 共享总线。
package board

import "machine"

// Pins 是自研 PCB 板级引脚集合；所有引脚在初始化阶段一次性配置，运行期只读。
type Pins struct {
	// UART1，115200 8N1（TX=PA9、RX=PA10），用于上位机协议与调试输出
	UART *machine.UART
	// 板载 LED，PC13，低电平点亮（Blue Pill）
	LED machine.Pin

	// TB6612FNG 双路电机：PWM 由 TIM4 产生（PB8/PB9，默认 20kHz），
	// AIN1/AIN2 控制左轮方向，BIN1/BIN2 控制右轮方向。
	PWMA, PWMB machine.Pin
	AIN1, AIN2 machine.Pin
	BIN1, BIN2 machine.Pin
	// STBY 是 TB6612 的使能脚（高有效）。PCB V2 默认把 STBY 硬件上拉到
	// 3.3V，因此构造驱动时 HasSTBY=false，不配置也不驱动该脚；若模块改接
	// GPIO，把 HasSTBY 置 true 即可使用 PB0。
	STBY machine.Pin

	// 增量编码器 A/B 相（正交解码）：定时器编号与引脚成对维护，
	// 避免改引脚后各应用/示例漏改定时器号触发启动 panic。
	EncLTimer    int
	EncLA, EncLB machine.Pin
	EncRTimer    int
	EncRA, EncRB machine.Pin

	// HC-SR04 超声波：Trig 输出触发脉冲，Echo 输入回波高电平宽度
	Trig, Echo machine.Pin

	// 红外避障（低有效）：遮挡时输出低电平，故配置为上拉输入
	IRLeft, IRRight machine.Pin

	// PS2 手柄四线串行接口（CLK/SEL/CMD/DAT），使用 firmware/driver/ps2
	PS2CLK, PS2SEL, PS2CMD, PS2DAT machine.Pin

	// 5 路循迹（低有效，压线=低电平），配置为上拉输入；Tracking5=PC14
	Tracking1, Tracking2, Tracking3, Tracking4, Tracking5 machine.Pin

	// I2C1：SCL=PB6、SDA=PB7，400kHz；OLED、PCA9685、MPU6050 共享
	I2CSCL, I2CSDA machine.Pin

	// PCA9685 16 路 PWM 舵机通道（I2C1 0x40），全仓唯一真相源：
	//   ch0：前轮转向舵机（仅 CAP_STEER_SERVO 生效）
	//   ch1：超声扫描舵机
	//   ch2：二维云台水平轴 Yaw
	//   ch3：二维云台俯仰轴 Pitch
	SteerServoChan  uint8
	SonarServoChan  uint8
	GimbalYawChan   uint8
	GimbalPitchChan uint8
}

// PCB 是自研 PCB 唯一主引脚表（Tracking5=PC14）。
// 注意 Tracking1..3 使用 JTAG 引脚，启动时必须先 DisableJTAG。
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

// Akeman 是 PCB 的兼容别名，供 firmware/examples 复用。
var Akeman = PCB

// MotorPWMTimer 是双车电机 PWM 定时器指针：&TIM4，通道映射到 PB8/PB9
// （PWMA/PWMB）；必须传指针以匹配 TinyGo machine.TIM 内部的指针身份判断。
// 注意：TIM4.Channel 会写 AFIO_MAPR，调用方必须在构造电机之后再次调用
// board.DisableJTAG()，防止 SWJ_CFG 被写回 000b 重开 JTAG。
// 与 TinyGo 默认节拍定时器冲突，见 scripts/patch-tinygo-f103-tick.sh。
var MotorPWMTimer = &machine.TIM4
