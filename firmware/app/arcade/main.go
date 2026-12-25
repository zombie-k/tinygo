//go:build tinygo

// Command arcade 是 Arcade 全功能差速固件入口（编译期零前轮转向死符号）。
package main

import (
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/runtime"
)

var (
	app  runtime.App
	spec = runtime.AppSpec{
		Name:             "Arcade",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] Arcade v2 firmware booting\r\n",
		Pins:             pins,
		Config:           cfg,
		MotorCalib:       motorCalib,
		MotorHasSTBY:     MOTOR_HAS_STBY,
		PauseOLEDOnAvoid: false,
		IMUYawAxis:       mpu6050.YAW_AXIS_X,
		IMUYawSign:       1, // 统一 CCW 左转为正（实车上电请按左手旋方向复核极性）
	}
)

func init() {
	runtime.EarlyInit(pins)
}

func main() {
	app.Run(caps, &spec)
}
