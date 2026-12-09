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
		Name:                  "AkeMan",
		Version:               FIRMWARE_VERSION,
		BootBanner:            "\r\n[STM32] AkeMan firmware booting\r\n",
		Pins:                  pins,
		Config:                cfg,
		MotorCalib:            motorCalib,
		MotorHasSTBY:          MOTOR_HAS_STBY,
		HasLine:               true,
		HasIR:                 true,
		HasSonarServoPWM:      true,
		SonarServoChan:        SONAR_SERVO_CHANNEL,
		PauseOLEDOnAvoid:      true,
		IMUYawAxis:            mpu6050.YAW_AXIS_Y,
		IMUYawSign:            1,
		MPUCalibrateMs:        MPU_CALIBRATE_DELAY_MS,
		SteeringServoChan:     STEERING_SERVO_CHANNEL,
		PS2ReadTicks:          PS2_READ_TICKS,
		IRReadTicks:           IR_READ_TICKS,
		SonarTriggerTicks:     SONAR_TRIGGER_TICKS,
		MPUUpdateTicks:        MPU_UPDATE_TICKS,
		EncoderReadTicks:      ENCODER_READ_TICKS,
		PS2ReconfigIntervalMs: PS2_RECONFIG_INTERVAL_MS,
		PS2FailLimit:          PS2_FAIL_LIMIT,
		TelemetryIntervalMs:   TELEMETRY_INTERVAL_MS,
		DrawIntervalMs:        DRAW_INTERVAL_MS,
		FlushIntervalMs:       FLUSH_INTERVAL_MS,
		DMAAbortMs:            DMA_ABORT_MS,
		SonarServoBaseMs:      SONAR_SERVO_BASE_MS,
		SonarServoMsPerDeg:    SONAR_SERVO_MS_PER_DEG,
		SonarMuteMaxMs:        SONAR_MUTE_MAX_MS,
	}
)

func init() {
	apprun.EarlyInit(pins)
}

func main() {
	app.Run(&spec)
}
