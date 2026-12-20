//go:build tinygo

// Command arcade 是 Arcade 全功能差速固件入口（含编码器/IMU/循迹/避障/二维云台，无前轮转向舵机）：
// 仅声明硬件规格并委托 apprun.App 运行。
package main

import (
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
)

var (
	app  apprun.App
	spec = apprun.AppSpec{
		Name:             "Arcade",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] Arcade firmware booting\r\n",
		Pins:             pins,
		Config:           cfg,
		MotorCalib:       motorCalib,
		MotorHasSTBY:     MOTOR_HAS_STBY,
		SonarServoTrimNs: SONAR_SERVO_TRIM_NS,
		PauseOLEDOnAvoid: true,
		IMUYawAxis:       mpu6050.YAW_AXIS_X,
		IMUYawSign:       -1,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(caps, &spec)
}
