package mpu6050

import (
	"errors"
	"time"

	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"tinygo.org/x/drivers"
	o "tinygo.org/x/drivers/mpu6050"
)

// 常见默认值
const (
	// CalibrateSamples 静止校准时陀螺采样次数
	CalibrateSamples = 256
	// GyroDeadzoneDefault 积分死区：约 1.5 °/s（单位 µ°/s）
	GyroDeadzoneDefault int32 = 1_500_000
	// MaxUpdateDtMs Update 允许的最大 dt，防止久未调用导致积分爆炸
	MaxUpdateDtMs int64 = 2000
)

// 偏航积分轴：车在平地上左右转时，绕的是「重力方向」那根轴。
const (
	YawAxisZ uint8 = 0 // 平放：重力 ≈ ±Z
	YawAxisY uint8 = 1 // 竖装常见：重力 ≈ ±Y
	YawAxisX uint8 = 2 // 另一种竖装：重力 ≈ ±X
)

// ErrNotConnected WHO_AM_I 不是 0x68
var ErrNotConnected = errors.New("mpu6050: not connected (WHO_AM_I)")

// Dev 标准车用设备：官方 Device + 零偏 + 偏航积分。
type Dev struct {
	dev o.Device

	gyroX0, gyroY0, gyroZ0 int32 // 零偏 µ°/s
	gyroDeadzone           int32 // µ°/s；0=关闭

	yawAxis uint8 // YawAxisZ / YawAxisY
	yawSign int32 // +1 / -1

	yawAccumulator int32 // 单位 µ°（见 integrateYawµdeg）
	lastTime       time.Time

	// 可选软件四元数（quaternion.go）；主路径不用
	q0, q1, q2, q3 int32
	quatTime       time.Time
}

// New 只构造对象，不访问总线。bus 须已 Configure。
func New(bus drivers.I2C) *Dev {
	return &Dev{
		dev:          o.New(bus),
		gyroDeadzone: GyroDeadzoneDefault,
		yawAxis:      YawAxisZ,
		yawSign:      1,
	}
}

// Configure 唤醒芯片并检查 WHO_AM_I。经 i2cbus 高优先级占用总线。
func (d *Dev) Configure() error {
	var err error
	var ok bool
	i2cbus.RunControl(func() {
		err = d.dev.Configure()
		if err != nil {
			return
		}
		ok = d.dev.Connected()
	})
	if err != nil {
		return err
	}
	if !ok {
		return ErrNotConnected
	}
	return nil
}

// Connected 读 WHO_AM_I（自行持锁）。
func (d *Dev) Connected() bool {
	var ok bool
	i2cbus.RunControl(func() { ok = d.dev.Connected() })
	return ok
}

// SetYawAxis 设置积分轴与符号。axis=YawAxisX|Y|Z；sign≥0 → +1，否则 -1。
func (d *Dev) SetYawAxis(axis uint8, sign int32) {
	switch axis {
	case YawAxisX:
		d.yawAxis = YawAxisX
	case YawAxisY:
		d.yawAxis = YawAxisY
	default:
		d.yawAxis = YawAxisZ
	}
	if sign < 0 {
		d.yawSign = -1
	} else {
		d.yawSign = 1
	}
}

// YawAxis 当前积分轴（YawAxisX/Y/Z）。
func (d *Dev) YawAxis() uint8 { return d.yawAxis }

// AutoSetYawAxis 车平放静止时，用重力选偏航轴：|accel| 最大的那根。
// 解决「竖装却用了俯仰轴」：上下抬头 yaw 会动、水平转向 yaw 不动。
// 保留已有 yawSign；方向反了再 SetYawAxis(axis, -1)。
func (d *Dev) AutoSetYawAxis() (axis uint8, ax, ay, az int32) {
	ax, ay, az = d.ReadAcceleration() // µg
	abs := func(v int32) int32 {
		if v < 0 {
			return -v
		}
		return v
	}
	axa, aya, aza := abs(ax), abs(ay), abs(az)
	axis = YawAxisZ
	max := aza
	if axa > max {
		axis, max = YawAxisX, axa
	}
	if aya > max {
		axis = YawAxisY
	}
	d.SetYawAxis(axis, d.yawSign)
	return axis, ax, ay, az
}

// SetGyroDeadzone 设置死区（µ°/s）；0 关闭。
func (d *Dev) SetGyroDeadzone(threshold int32) {
	if threshold < 0 {
		threshold = 0
	}
	d.gyroDeadzone = threshold
}

// SetGyroOffset / GetGyroOffset 手动读写零偏（µ°/s）。
func (d *Dev) SetGyroOffset(x, y, z int32) { d.gyroX0, d.gyroY0, d.gyroZ0 = x, y, z }
func (d *Dev) GetGyroOffset() (x, y, z int32) {
	return d.gyroX0, d.gyroY0, d.gyroZ0
}
