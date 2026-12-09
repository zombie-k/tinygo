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
		PauseOLEDOnAvoid: true,
		// 实测模块立装：Y=俯仰、Z=翻滚，竖直偏航轴为 X
		IMUYawAxis:            mpu6050.YAW_AXIS_X,
		IMUYawSign:            -1,
		MPUCalibrateMs:        MPU_CALIBRATE_DELAY_MS,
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
