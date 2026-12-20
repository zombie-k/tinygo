//go:build tinygo

// Command akeman 是 AkeMan 全功能固件入口（含前轮转向舵机 ch0 + 二维云台 ch2/ch3）：
// 仅声明硬件规格并委托 apprun.App 运行。
package main

import (
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
)

var (
	app  apprun.App
	spec = apprun.AppSpec{
		Name:             "AkeMan",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] AkeMan firmware booting\r\n",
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
