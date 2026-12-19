//go:build tinygo

// Command akeman 是 AkeMan（PCB V2 完整版）固件入口：仅声明硬件规格并委托 apprun.App 运行。
package main

import (
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
)

var (
	app  apprun.App
	spec = apprun.AppSpec{
		Name:              "AkeMan",
		Version:           FIRMWARE_VERSION,
		BootBanner:        "\r\n[STM32] AkeMan firmware booting\r\n",
		Pins:              pins,
		Config:            cfg,
		MotorCalib:        motorCalib,
		MotorHasSTBY:      MOTOR_HAS_STBY,
		HasLine:           true,
		HasIR:             true,
		HasSonarServoPWM:  true,
		SonarServoChan:    SONAR_SERVO_CHANNEL,
		SonarServoTrimNs:  SONAR_SERVO_TRIM_NS,
		PauseOLEDOnAvoid:  true,
		IMUYawAxis:        mpu6050.YAW_AXIS_X,
		IMUYawSign:        -1,
		SteeringServoChan: STEERING_SERVO_CHANNEL,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(&spec)
}
