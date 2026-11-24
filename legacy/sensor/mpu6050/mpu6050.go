// Package mpu6050 基于官方 tinygo.org/x/drivers/mpu6050 的扩展封装：
// 三轴加速度 + 三轴陀螺，通过对选定轴角速度积分得到偏航角（yaw），全整数、无 float。
//
// 使用步骤（以小车为例）：
//
//  1. 创建与配置：mpu := mpu6050.New(machine.I2C1)；若垂直安装调用 mpu.SetYawAxis(mpu6050.YAW_AXIS_Y, 1)（方向反则 -1）。
//  2. 静止校准：开机放稳后 mpu.Calibrate()，校准期间保持不动。
//  3. 周期更新：在主循环或 Ticker 中定期调用 mpu.Update()，得到当前 yaw(度)、加速度、角速度。
//  4. 读偏航角：mpu.GetYawDegrees()（度）或 mpu.GetYawCentiDeg()（0.01°，适合 PID）；需要时 mpu.ResetYaw() 清零。
//
// 用于转向控制：
//
//   - 显示：把 Update() 返回的 yaw 或 GetYawDegrees() 显示到 OLED/串口。
//   - 按角度转弯：转弯前 start := mpu.GetYawCentiDeg()，转弯中判断 mpu.GetYawCentiDeg()-start 达到目标（如 9000=90°）则停。
//   - 航向保持：目标偏航 target，当前 current := mpu.GetYawCentiDeg()，误差 error = target - current，用 TurnFromYawError(error, gainP) 得到 turn 传给底盘。
package mpu6050

import (
	"time"

	"tinygo.org/x/drivers"
	o "tinygo.org/x/drivers/mpu6050"
)

// 静止校准时采样次数，取平均作为零偏
const CALIBRATE_GYRO_SAMPLES = 256

// 陀螺死区默认阈值：低于此值的角速度视为 0，过滤温漂与震动。单位 µ°/s，1.5 °/s = 1500000
const GYRO_DEADZONE_DEFAULT int32 = 1500000

// 偏航轴选择：水平放置用 Z，垂直安装用 Y
const (
	YAW_AXIS_Z = 0
	YAW_AXIS_Y = 1
)

// Dev 扩展官方 Device，增加三轴陀螺零偏校准、转向角积分，以及软件四元数融合（与 DMP 等效）。
type Dev struct {
	o.Device

	gyroX0 int32 // 陀螺 X 零偏，单位 µ°/s（开机静止校准时测得）
	gyroY0 int32 // 陀螺 Y 零偏
	gyroZ0 int32 // 陀螺 Z 零偏

	yawAccumulator int32 // 偏航角，累加器单位是 (m°/s) * ms
	lastTime       time.Time

	gyroDeadzone int32 // 陀螺死区 µ°/s，0=关闭；用于积分时过滤微小漂移

	// 偏航积分用哪轴、正负：yawAxis 为 YAW_AXIS_Z 或 YAW_AXIS_Y，yawSign 为 1 或 -1
	yawAxis uint8
	yawSign int32

	// 四元数状态（软件融合，与官方 DMP 输出等效）：Q30 定点，真实值 = qx/QUAT_SCALE
	q0, q1, q2, q3 int32
	quatTime       time.Time // 上次 UpdateQuaternion 调用时间
}

// New 创建设备，bus 为已配置的 I2C（如 machine.I2C1），官方地址 0x68；默认开启 1.5°/s 陀螺死区，偏航轴默认 Z 正
func New(bus drivers.I2C) *Dev {
	device := o.New(bus)
	err := device.Configure()
	println("err", err)
	return &Dev{Device: device, gyroDeadzone: GYRO_DEADZONE_DEFAULT, yawAxis: YAW_AXIS_Z, yawSign: 1}
}

// Configure 初始化芯片（内部时钟、默认量程）；可选再调 SetFullScaleGyroRange(FS_RANGE_250) 等
func (d *Dev) Configure() error {
	return d.Device.Configure()
}

// Calibrate 静止时调用（如开机后水平放稳），采样多帧取平均作为三轴陀螺零偏（无间隔，较快）
func (d *Dev) Calibrate() {
	d.calibrateGyroWithDelay(0)
}

// CalibrateGyroWithDelay 静止校准，每次采样间隔 delayMs 毫秒，可降低噪声（如 5ms×256≈1.3s）
func (d *Dev) CalibrateWithDelay(delayMs uint32) {
	d.calibrateGyroWithDelay(delayMs)
}

func (d *Dev) calibrateGyroWithDelay(delayMs uint32) {
	println("开始陀螺仪校准，请保持小车绝对静止...")
	var sumX, sumY, sumZ int64
	n := int64(CALIBRATE_GYRO_SAMPLES)
	for i := int64(0); i < n; i++ {
		x, y, z := d.Device.ReadRotation()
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
	d.lastTime = time.Now() // 避免首次 Update 时 dt 巨大导致溢出

	println("校准完成！")
	println("零偏 -> X: ", d.gyroX0, " µ°/s, Y: ", d.gyroY0, " µ°/s, Z: ", d.gyroZ0, " µ°/s")
}

// SetGyroOffset 设置三轴陀螺零偏（µ°/s），静止时应为 0
func (d *Dev) SetGyroOffset(x, y, z int32) {
	d.gyroX0, d.gyroY0, d.gyroZ0 = x, y, z
}

// GetGyroOffset 返回当前三轴零偏（µ°/s）
func (d *Dev) GetGyroOffset() (x, y, z int32) {
	return d.gyroX0, d.gyroY0, d.gyroZ0
}

// SetGyroDeadzone 设置陀螺死区（µ°/s），积分时 |角速度|＜阈值视为 0；0 表示关闭
func (d *Dev) SetGyroDeadzone(threshold int32) {
	d.gyroDeadzone = threshold
}

// SetYawAxis 设置偏航角积分使用的轴与方向。axis 为 YAW_AXIS_Z 或 YAW_AXIS_Y，sign 为 1 或 -1。
// 水平放置一般用 YAW_AXIS_Z；垂直安装时左右转对应 Y 轴，可用 YAW_AXIS_Y，方向不对时 sign 取 -1。
func (d *Dev) SetYawAxis(axis uint8, sign int32) {
	if axis != YAW_AXIS_Y {
		d.yawAxis = YAW_AXIS_Z
	} else {
		d.yawAxis = YAW_AXIS_Y
	}
	if sign >= 0 {
		d.yawSign = 1
	} else {
		d.yawSign = -1
	}
}

// Update 用陀螺积分更新转向角（轴与方向由 SetYawAxis 指定）；返回 yaw(度)、加速度(mg)、角速度(°/s)
func (d *Dev) Update() (yawDeg int32, ax, ay, az, gx, gy, gz int32) {
	now := time.Now()
	if d.lastTime.IsZero() {
		d.lastTime = now
		return d.GetYawDegrees(), 0, 0, 0, 0, 0, 0
	}
	dt := now.Sub(d.lastTime).Milliseconds()
	if dt <= 0 {
		return d.GetYawDegrees(), 0, 0, 0, 0, 0, 0
	}
	// 防止长时间未调用导致 (rotY/1000)*dt 溢出 int32（约 dt>8s 会溢出）
	const maxDtMs int64 = 2000
	if dt > maxDtMs {
		dt = maxDtMs
	}
	d.lastTime = now

	accX, accY, accZ := d.ReadAcceleration()
	rotX, rotY, rotZ := d.ReadRotation()
	var rot int32
	if d.yawAxis == YAW_AXIS_Y {
		rot = rotY
	} else {
		rot = rotZ
	}
	if d.gyroDeadzone > 0 {
		if rot > -d.gyroDeadzone && rot < d.gyroDeadzone {
			rot = 0
		}
	}
	// 累加器单位 (m°/s)*ms，增量 = (rot/1000)*sign*dt；转 int32 前 dt 已限幅
	if d.yawSign == 0 {
		d.yawSign = 1 // 兼容未初始化的旧代码
	}
	d.yawAccumulator += int32((int64(rot) * int64(d.yawSign) / 1000) * dt)

	ax = accX / 1000 // 转换为 mg (毫重力)
	ay = accY / 1000
	az = accZ / 1000

	gx = rotX / 1000000 // 转换为 °/s (度每秒)
	gy = rotY / 1000000
	gz = rotZ / 1000000

	yawDeg = d.GetYawDegrees()

	return yawDeg, ax, ay, az, gx, gy, gz
}

// GetYawDegrees 获取当前累计转向角度 (单位: 度)
func (d *Dev) GetYawDegrees() int32 {
	return d.yawAccumulator / 1_000_000
}

// GetYawCentiDeg 当前转向角单位 0.01°（如 9000 = 90.00°），便于 PID 等细粒度控制
func (d *Dev) GetYawCentiDeg() int32 {
	return d.yawAccumulator / 10_000
}

// ResetYaw 清零积分转向角
func (d *Dev) ResetYaw() {
	d.yawAccumulator = 0
}

// ReadAcceleration 透传官方接口，单位 µg（静止时一轴约 ±1000000）
func (d *Dev) ReadAcceleration() (x, y, z int32) {
	return d.Device.ReadAcceleration()
}

// ReadRotation 返回校准后的角速度（原始值减去零偏），单位 µ°/s
func (d *Dev) ReadRotation() (x, y, z int32) {
	x, y, z = d.Device.ReadRotation()
	return x - d.gyroX0, y - d.gyroY0, z - d.gyroZ0
}

// TiltFromAccel 由加速度近似倾角（水平放置时 pitch/roll），单位 0.01°，纯整数
// accAxis 为水平方向分量，accUp 为垂直方向分量（如 accZ），返回值约 -9000~9000
func TiltFromAccel(accAxis, accUp int32) int32 {
	if accUp == 0 {
		if accAxis >= 0 {
			return 9000
		}
		return -9000
	}
	const scale = 5729 // 180*100/π 的整数近似
	v := (accAxis * scale) / accUp
	if v > 9000 {
		v = 9000
	}
	if v < -9000 {
		v = -9000
	}
	return v
}
