package mpu6050

import (
	"errors"
	"time"

	"github.com/zombie-k/tinygo/pkg/i2cbus"
)

// ErrI2CBusy 总线锁拿不到（极少见）
var ErrI2CBusy = errors.New("mpu6050: i2c busy")

// Calibrate 静止校准：采 CalibrateSamples 帧陀螺平均为零偏，并清零偏航。
// 调用期间请保持模块绝对静止。
func (d *Dev) Calibrate() error {
	return d.CalibrateWithDelay(0)
}

// CalibrateWithDelay 同上，采样间隔 delayMs（如 2~5）可略降噪声。
// 每次采样单独 RunControl，避免长时间占死 OLED 总线。
func (d *Dev) CalibrateWithDelay(delayMs uint32) error {
	n := int64(CalibrateSamples)
	var sumX, sumY, sumZ int64

	for i := int64(0); i < n; i++ {
		var x, y, z int32
		var got bool
		i2cbus.RunControl(func() {
			x, y, z = d.dev.ReadRotation()
			got = true
		})
		if !got {
			return ErrI2CBusy
		}
		sumX += int64(x)
		sumY += int64(y)
		sumZ += int64(z)
		if delayMs > 0 {
			time.Sleep(time.Duration(delayMs) * time.Millisecond)
		}
	}

	d.gyroX0 = int32(sumX / n)
	d.gyroY0 = int32(sumY / n)
	d.gyroZ0 = int32(sumZ / n)
	d.yawAccumulator = 0
	d.lastTime = time.Now()
	return nil
}
