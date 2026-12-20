//go:build tinygo

// Command enc 是 Arcade 差速编码器闭环版固件入口：仅声明硬件规格并委托 apprun.App 运行。
package main

import "github.com/zombie-k/tinygo/firmware/internal/apprun"

var (
	app  apprun.App
	spec = apprun.AppSpec{
		Name:             "Arcade",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] Arcade(enc) firmware booting\r\n",
		Pins:             pins,
		Config:           cfg,
		MotorCalib:       motorCalib,
		MotorHasSTBY:     MOTOR_HAS_STBY,
		SonarServoChan:   SONAR_SERVO_CHANNEL,
		SonarServoTrimNs: SONAR_SERVO_TRIM_NS,
		PauseOLEDOnAvoid: false,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(caps, &spec)
}
