package mpu6050

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/i2cbus"
)

// ReadAcceleration 原始加速度 µg（静止时一轴约 ±1e6）。自行 RunControl。
func (d *Dev) ReadAcceleration() (x, y, z int32) {
	i2cbus.RunControl(func() { x, y, z = d.dev.ReadAcceleration() })
	return
}

// ReadRotation 校准后角速度 µ°/s（原始 − 零偏）。自行 RunControl。
func (d *Dev) ReadRotation() (x, y, z int32) {
	var rx, ry, rz int32
	i2cbus.RunControl(func() { rx, ry, rz = d.dev.ReadRotation() })
	return rx - d.gyroX0, ry - d.gyroY0, rz - d.gyroZ0
}

// readSensorsLocked 假定调用方已在 i2cbus 临界区（或仅单线程无锁）。
func (d *Dev) readSensorsLocked() (ax, ay, az, gx, gy, gz int32) {
	ax, ay, az = d.dev.ReadAcceleration()
	rx, ry, rz := d.dev.ReadRotation()
	gx, gy, gz = rx-d.gyroX0, ry-d.gyroY0, rz-d.gyroZ0
	return
}

// Update 读传感器并积分偏航。经 i2cbus.RunControl。
//
// 返回：
//
//	yawDeg — 累计偏航（度）
//	ax,ay,az — 加速度 mg
//	gx,gy,gz — 角速度 °/s（已减零偏）
func (d *Dev) Update() (yawDeg, ax, ay, az, gx, gy, gz int32) {
	now := time.Now()
	if d.lastTime.IsZero() {
		d.lastTime = now
		return d.GetYawDegrees(), 0, 0, 0, 0, 0, 0
	}
	dt := now.Sub(d.lastTime).Milliseconds()
	if dt <= 0 {
		return d.GetYawDegrees(), 0, 0, 0, 0, 0, 0
	}
	if dt > MaxUpdateDtMs {
		dt = MaxUpdateDtMs
	}
	d.lastTime = now

	var rax, ray, raz, rgx, rgy, rgz int32
	i2cbus.RunControl(func() {
		rax, ray, raz, rgx, rgy, rgz = d.readSensorsLocked()
	})

	omega := applyDeadzone(selectAxis(d.yawAxis, rgx, rgy, rgz), d.gyroDeadzone)
	d.yawAccumulator += integrateYawµdeg(omega, d.yawSign, dt)

	ax = rax / 1000
	ay = ray / 1000
	az = raz / 1000
	gx = rgx / 1_000_000
	gy = rgy / 1_000_000
	gz = rgz / 1_000_000
	yawDeg = d.GetYawDegrees()
	return
}

// GetYawDegrees 累计偏航，单位：度。
func (d *Dev) GetYawDegrees() int32 { return µdegToDegrees(d.yawAccumulator) }

// GetYawCentiDeg 累计偏航，单位：0.01°（9000 = 90°）。
func (d *Dev) GetYawCentiDeg() int32 { return µdegToCentiDeg(d.yawAccumulator) }

// ResetYaw 清零相对偏航（不改零偏）。
func (d *Dev) ResetYaw() { d.yawAccumulator = 0 }

// TiltFromAccel 由加速度近似倾角（0.01°），水平安装时可用。
func TiltFromAccel(accAxis, accUp int32) int32 {
	if accUp == 0 {
		if accAxis >= 0 {
			return 9000
		}
		return -9000
	}
	const scale = 5729 // ≈ 180*100/π
	v := (accAxis * scale) / accUp
	if v > 9000 {
		v = 9000
	}
	if v < -9000 {
		v = -9000
	}
	return v
}
