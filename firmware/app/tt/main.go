//go:build tinygo

// Command tt 是两轮 TT 马达固件入口：仅声明硬件规格并委托 apprun.App 运行。
package main

import (
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
)

var (
	app  apprun.App
	spec = apprun.AppSpec{
		Name:             "TT",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] TT firmware booting\r\n",
		Pins:             pins,
		Config:           cfg,
		MotorCalib:       motorCalib,
		MotorHasSTBY:     MOTOR_HAS_STBY,
		HasLine:          true,
		HasIR:            true,
		HasSonarServoPWM: true,
		SonarServoChan:   SONAR_SERVO_CHANNEL,
		SonarServoTrimNs: SONAR_SERVO_TRIM_NS,
		PauseOLEDOnAvoid: true,
		// 实测模块立装：Y=俯仰、Z=翻滚，竖直偏航轴为 X
		IMUYawAxis: mpu6050.YAW_AXIS_X,
		IMUYawSign: -1,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(&spec)
}
