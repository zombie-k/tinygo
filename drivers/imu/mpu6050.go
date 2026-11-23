//go:build tinygo

package imu

import (
	"time"

	"tinygo.org/x/drivers"
	o "tinygo.org/x/drivers/mpu6050"
)

// MPU6050 是 MPU6050 的硬件实现，封装官方驱动并做零偏校准与偏航积分。
type MPU6050 struct {
	o.Device

	gyroX0 int32 // 陀螺零偏，µ°/s
	gyroY0 int32
	gyroZ0 int32

	yawAxis   uint8
	yawSign   int32
	yaw       *YawIntegrator
	lastNanos int64 // 上次 Update 的 UnixNano；避免 time.Time 字段进入接口反射元数据
	healthy   bool
}

// NewMPU6050 初始化 MPU6050；Configure 失败时 Healthy=false。
func NewMPU6050(bus drivers.I2C) *MPU6050 {
	dev := o.New(bus)
	err := dev.Configure()
	d := &MPU6050{
		Device:    dev,
		yawAxis:   YawAxisZ,
		yawSign:   1,
		yaw:       NewYawIntegrator(YawConfig{DeadzoneMicro: 1_500_000, MaxDtMs: 2000, Sign: 1}),
		lastNanos: time.Now().UnixNano(),
		healthy:   err == nil,
	}
	return d
}

// Healthy 返回配置是否成功。
func (d *MPU6050) Healthy() bool { return d.healthy }

// SetYawAxis 选择积分轴与方向；axis 非 Y 时按 Z 处理。
func (d *MPU6050) SetYawAxis(axis uint8, sign int32) {
	if axis == YawAxisY {
		d.yawAxis = YawAxisY
	} else {
		d.yawAxis = YawAxisZ
	}
	if sign >= 0 {
		d.yawSign = 1
	} else {
		d.yawSign = -1
	}
	d.yaw.SetSign(d.yawSign)
}

// Calibrate 静止采样 256 次求三轴陀螺零偏，并清零偏航。
func (d *MPU6050) Calibrate() {
	const samples = 256
	var sx, sy, sz int64
	for i := 0; i < samples; i++ {
		x, y, z := d.Device.ReadRotation()
		sx += int64(x)
		sy += int64(y)
		sz += int64(z)
	}
	d.gyroX0 = int32(sx / samples)
	d.gyroY0 = int32(sy / samples)
	d.gyroZ0 = int32(sz / samples)
	d.yaw.Reset()
	d.lastNanos = time.Now().UnixNano()
}

// Update 读取一次加速度/角速度，更新偏航并返回采样。
func (d *MPU6050) Update() Sample {
	now := time.Now().UnixNano()
	dt := (now - d.lastNanos) / 1_000_000
	d.lastNanos = now

	ax, ay, az := d.Device.ReadAcceleration()
	rx, ry, rz := d.Device.ReadRotation()
	rx -= d.gyroX0
	ry -= d.gyroY0
	rz -= d.gyroZ0

	rot := rz
	if d.yawAxis == YawAxisY {
		rot = ry
	}
	yaw := d.yaw.Update(rot, dt)

	return Sample{
		YawCentiDeg: yaw,
		AccelMG:     [3]int32{ax / 1000, ay / 1000, az / 1000},
		GyroDPS:     [3]int32{rx / 1_000_000, ry / 1_000_000, rz / 1_000_000},
		Valid:       d.healthy,
	}
}

// YawCentiDeg 返回当前偏航（0.01°）。
func (d *MPU6050) YawCentiDeg() int32 { return d.yaw.YawCentiDeg() }

// ResetYaw 清零偏航。
func (d *MPU6050) ResetYaw() { d.yaw.Reset() }

// ReadAcceleration 透传官方驱动（µg）。
func (d *MPU6050) ReadAcceleration() (int32, int32, int32) {
	return d.Device.ReadAcceleration()
}

// ReadRotation 返回扣除零偏后的角速度（µ°/s）。
func (d *MPU6050) ReadRotation() (int32, int32, int32) {
	x, y, z := d.Device.ReadRotation()
	return x - d.gyroX0, y - d.gyroY0, z - d.gyroZ0
}
