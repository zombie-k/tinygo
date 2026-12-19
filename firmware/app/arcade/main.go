//go:build tinygo

// Command arcade 是 Arcade（PCB V2 简化版）固件入口：仅声明硬件规格并委托 apprun.App 运行。
package main

import "github.com/zombie-k/tinygo/firmware/internal/apprun"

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
		HasLine:          true,
		HasIR:            false,
		HasSonarServoPWM: true,
		SonarServoChan:   SONAR_SERVO_CHANNEL,
		SonarServoTrimNs: SONAR_SERVO_TRIM_NS,
		PauseOLEDOnAvoid: false,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(&spec)
}
