package main

import (
	"github.com/zombie-k/tinygo/pkg/board"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/oleddma"
	"github.com/zombie-k/tinygo/pkg/servoctrl"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
	"machine"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

// PCB V2 — 引脚见 pkg/board.Akeman
var pins = board.Akeman

var (
	uart = pins.UART
	led  = pins.LED

	driver   *motor.L298N
	servoCtl *servoctrl.Controller
	oled     *oleddma.Device
	hub      *device.SensorHub
	mpu      *mpu6050.Dev
	encLeft  *encoder.HardwareEncoder
	encRight *encoder.HardwareEncoder
)

func bootPeripherals() {
	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	time.Sleep(200 * time.Millisecond)

	mpu = mpu6050.New(machine.I2C1)
	mpu.SetYawAxis(mpu6050.YawAxisY, 1)
	uart.Write([]byte("[STM32] MPU6050: 2s 后校准，请保持静止...\r\n"))
	time.Sleep(2 * time.Second)
	i2cbus.RunControl(func() {
		mpu.Calibrate()
	})
	uart.Write([]byte("[STM32] [Module] MPU6050 Loaded.\r\n"))

	driver = motor.NewL298N(board.MotorPWMTimer, pins.PWMA, pins.PWMB, pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2)
	driver.Stop()
	encLeft = encoder.NewHardwareEncoder(3, pins.EncLA, pins.EncLB)
	encRight = encoder.NewHardwareEncoder(2, pins.EncRA, pins.EncRB)
	uart.Write([]byte("[STM32] [Module] L298N motor driver Loaded.\r\n"))

	servos := pca9685.New(machine.I2C1, 0x40)
	i2cbus.RunControl(func() {
		servos.Configure(pca9685.PWMConfig{Period: servoctrl.PeriodNs})
	})
	servoCtl = servoctrl.New(&servos)
	uart.Write([]byte("[STM32] [Module] PCA9685 Loaded.\r\n"))

	oled = oleddma.New(machine.I2C1, 0x3C)
	oled.Init()
	oled.ShowLine(0, "System Init...")
	oled.Flush()
	uart.Write([]byte("[STM32] [Module] OLED DMA Loaded.\r\n"))

	hub = device.NewSensorHub()
	hub.RegisterDigital(pins.IRLeft, ioctrl.BitIrFrontLeft, 1)
	hub.RegisterDigital(pins.IRRight, ioctrl.BitIrFrontRight, 1)
	hub.EnableDigitalInterrupts()
	uart.Write([]byte("[STM32] [Module] IR Loaded.\r\n"))
}
