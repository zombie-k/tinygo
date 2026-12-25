//go:build tinygo

// Command akeman 是 AkeMan 全功能固件入口（含前轮转向舵机 ch0 + 二维云台 ch2/ch3，Pitch 中位 75°）。
package main

import (
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/runtime"
)

var (
	app  runtime.App
	spec = runtime.AppSpec{
		Name:             "AkeMan",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] AkeMan v2 firmware booting\r\n",
		Pins:             pins,
		Config:           cfg,
		MotorCalib:       motorCalib,
		MotorHasSTBY:     MOTOR_HAS_STBY,
		PauseOLEDOnAvoid: false, // 129B 单页 DMA 仅 2.9ms，避障期间零饥饿无需停刷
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
