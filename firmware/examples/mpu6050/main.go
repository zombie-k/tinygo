//go:build tinygo

// Command mpu6050 是 MPU6050 2B 单轴陀螺突发读与纯 32 位偏航积分带板冒烟示例。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.PCB
	board.DisableJTAG()

	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	dwt.Enable()

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	dev, err := mpu6050.New(machine.I2C1)
	if err != nil {
		_, _ = pins.UART.Write([]byte("[smoke/mpu6050] init failed\r\n"))
		for {
			pins.LED.Set(!pins.LED.Get())
			time.Sleep(300 * time.Millisecond)
		}
	}
	dev.SetYawAxis(mpu6050.YAW_AXIS_X, 1)
	_, _ = pins.UART.Write([]byte("[smoke/mpu6050] keep still 2s, calibrating...\r\n"))
	time.Sleep(2 * time.Second)
	dev.Calibrate()

	var (
		nowMs uint32
		buf   [64]byte
	)
	for tick := uint32(0); ; tick++ {
		yaw := dev.UpdateAt(nowMs)
		if tick%25 == 0 {
			line := append(buf[:0], "[smoke/mpu6050] yaw_cdeg="...)
			line = textfmt.AppendInt32(line, yaw)
			line = append(line, " rate="...)
			line = textfmt.AppendInt32(line, dev.YawRateCentiDegPerSec())
			line = append(line, '\r', '\n')
			_, _ = pins.UART.Write(line)
			pins.LED.Set(!pins.LED.Get())
		}
		time.Sleep(20 * time.Millisecond)
		nowMs += 20
	}
}
