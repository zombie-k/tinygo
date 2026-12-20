//go:build tinygo

// Command follow 是行人跟随差速 + 二维云台固件入口：仅声明硬件规格并委托 apprun.App 运行。
package main

import "github.com/zombie-k/tinygo/firmware/internal/apprun"

var (
	app  apprun.App
	spec = apprun.AppSpec{
		Name:             "Follow",
		Version:          FIRMWARE_VERSION,
		BootBanner:       "\r\n[STM32] follow firmware booting\r\n",
		BootOLED:         "follow boot",
		Pins:             pins,
		Config:           cfg,
		MotorCalib:       motorCalib,
		MotorHasSTBY:     MOTOR_HAS_STBY,
		SonarServoChan:   sonarChannel,
		SonarServoTrimNs: sonarServoTrimNs,
		PauseOLEDOnAvoid: false,
		GimbalPitchChan:  pitchChannel,
		GimbalYawChan:    yawChannel,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(caps, &spec)
}
