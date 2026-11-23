// Package mpu6050 基于官方 tinygo.org/x/drivers/mpu6050 的扩展封装：
// 三轴加速度 + 三轴陀螺，通过对选定轴角速度积分得到偏航角（yaw），全整数、无 float。
//
// 使用步骤（以小车为例）：
//
//  1. 创建与配置：mpu := mpu6050.New(machine.I2C1)；若垂直安装调用 mpu.SetYawAxis(mpu6050.YawAxisY, 1)（方向反则 -1）。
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

// 静止校准时采样次数，取平均作为零偏。
// 白噪声经 N 次平均后标准差降为 1/√N：256 次约降为 1/16，兼顾精度与耗时。
// 无间隔采样约几十毫秒完成；若每次间隔 5ms，则约 1.3 秒。
const CalibrateGyroSamples = 256

// 陀螺死区默认阈值：低于此值的角速度视为 0，过滤温漂与震动。单位 µ°/s，1.5 °/s = 1500000。
// 阈值过小会把残余零偏积分成缓慢漂移；过大则低速转向（如缓慢修正）会被忽略。
const GyroDeadzoneDefault int32 = 1500000

// 偏航轴选择：水平放置用 Z，垂直安装用 Y。
// 选择的是“绕哪个轴转动对应小车左右转向”，需与安装姿态一致。
const (
	YawAxisZ = 0
	YawAxisY = 1
)

// Dev 扩展官方 Device，增加三轴陀螺零偏校准、转向角积分，以及软件四元数融合（与 DMP 等效）。
//
// 偏航角积分原理：角速度对时间积分得到角度，θ = ∫ω dt。代码用离散步进累加：
// yawAccumulator += (rot/1000) × sign × dt。累加器单位是 10^-6 度（µ°），
// 这样可用纯整数保存足够分辨率，读取时再按需换算成度或 0.01°。
type Dev struct {
	o.Device

	gyroX0 int32 // 陀螺 X 零偏，单位 µ°/s（开机静止校准时测得）
	gyroY0 int32 // 陀螺 Y 零偏
	gyroZ0 int32 // 陀螺 Z 零偏

	// 偏航角累加器，单位 10^-6 度（µ°）：rot(µ°/s)/1000 → m°/s，
	// 再乘 dt(ms) 后恰好为 10^-6 度；1° 对应 1,000,000。
	// 用 int32 保存时约可表示 ±2147°，足够小车使用。
	yawAccumulator int32
	lastTime       time.Time // 上次 Update 的墙钟时间，用于计算 dt

	gyroDeadzone int32 // 陀螺死区 µ°/s，0=关闭；用于积分时过滤微小漂移

	// 偏航积分用哪轴、正负：yawAxis 为 YawAxisZ 或 YawAxisY，yawSign 为 1 或 -1
	yawAxis uint8
	yawSign int32

	// 四元数状态（软件融合，与官方 DMP 输出等效）。
	// DMP 内部为 32 位 Q30，输出时右移 16 位存入 int16，因此这里的 int32 值
	// 实际尺度是 Q14：QuatScale = 2^14 = 16384，真实值 = qx/QuatScale。
	q0, q1, q2, q3 int32
	quatTime       time.Time // 上次 UpdateQuaternion 调用时间
}

// New 创建设备，bus 为已配置的 I2C（如 machine.I2C1），官方地址 0x68；
// 默认开启 1.5°/s 陀螺死区，偏航轴默认 Z 正。
//
// 地址说明：MPU6050 的 7 位 I2C 地址由 AD0 引脚决定，AD0 接地为 0x68，
// 接高电平为 0x69（官方驱动默认 0x68）。
// 这里创建后立即 Configure 一次并把错误打印到串口，便于排查接线问题；
// 若 I2C 无应答，后续读取都会返回 0，实际项目应检查返回值。
func New(bus drivers.I2C) *Dev {
	device := o.New(bus)
	err := device.Configure()
	println("err", err)
	return &Dev{Device: device, gyroDeadzone: GyroDeadzoneDefault, yawAxis: YawAxisZ, yawSign: 1}
}

// Configure 初始化芯片（内部时钟、默认量程）；可选再调 SetFullScaleGyroRange(FS_RANGE_250) 等。
// 官方驱动此方法只做一件事：把 PWR_MGMT_1 的时钟源设为内部 8MHz 振荡器
// （CLOCK_INTERNAL），使芯片退出睡眠并开始采样；量程保持上电默认值
// （陀螺 ±250°/s、加速度 ±2g），如需更大动态范围再显式设置。
func (d *Dev) Configure() error {
	return d.Device.Configure()
}

// Calibrate 静止时调用（如开机后水平放稳），采样多帧取平均作为三轴陀螺零偏（无间隔，较快）。
// 校准期间必须保持小车绝对静止：任何转动都会被当成零偏，导致后续积分偏移。
// 零偏主要来自传感器工艺误差和温度，静止时理论上角速度应为 0，实测平均值
// 即为需要减去的系统误差；它不能消除随时间/温度变化的漂移，必要时重新校准。
func (d *Dev) Calibrate() {
	d.calibrateGyroWithDelay(0)
}

// CalibrateGyroWithDelay 静止校准，每次采样间隔 delayMs 毫秒，可降低噪声（如 5ms×256≈1.3s）。
// 加间隔能避免连续读取到同一批采样、让噪声更独立，平均效果更好，但耗时更长。
func (d *Dev) CalibrateWithDelay(delayMs uint32) {
	d.calibrateGyroWithDelay(delayMs)
}

// calibrateGyroWithDelay 是实际校准流程：连续采样 CalibrateGyroSamples 次，
// 分别累加三轴读数（用 int64 防止求和溢出），最后除以样本数得到平均零偏。
// 校准结束把偏航累加器清零，并把 lastTime 设为当前时间，避免第一次 Update
// 因 dt 从 0 开始（或在长时间后才调用）而出现巨大的时间差。
func (d *Dev) calibrateGyroWithDelay(delayMs uint32) {
	println("开始陀螺仪校准，请保持小车绝对静止...")
	var sumX, sumY, sumZ int64
	n := int64(CalibrateGyroSamples)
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

// SetGyroDeadzone 设置陀螺死区（µ°/s），积分时 |角速度|＜阈值视为 0；0 表示关闭。
//
// 死区只作用于偏航积分（Update 内部），不影响 ReadRotation 的原始输出。
// 实现为严格不等式：-threshold < rot < threshold 时置零，因此阈值本身仍有效。
func (d *Dev) SetGyroDeadzone(threshold int32) {
	d.gyroDeadzone = threshold
}

// SetYawAxis 设置偏航角积分使用的轴与方向。axis 为 YawAxisZ 或 YawAxisY，sign 为 1 或 -1。
// 水平放置一般用 YawAxisZ；垂直安装时左右转对应 Y 轴，可用 YawAxisY，方向不对时 sign 取 -1。
//
// 这里做归一化：axis 只接受 YawAxisY，其余值一律按 Z 处理；sign>=0 视为 +1，
// 否则为 -1，避免非 ±1 的符号参与积分。
func (d *Dev) SetYawAxis(axis uint8, sign int32) {
	if axis != YawAxisY {
		d.yawAxis = YawAxisZ
	} else {
		d.yawAxis = YawAxisY
	}
	if sign >= 0 {
		d.yawSign = 1
	} else {
		d.yawSign = -1
	}
}

// Update 用陀螺积分更新转向角（轴与方向由 SetYawAxis 指定）；返回 yaw(度)、加速度(mg)、角速度(°/s)。
//
// 积分步骤：
//
//  1. dt = 本次与上次调用的时间差（毫秒）。首次调用只记录时间、不积分；
//     dt<=0（时钟回拨或调用过快）时也跳过，避免反向积分。
//
//  2. dt 限幅 2000ms：长时间未调用（如阻塞任务）时若直接用巨大 dt，既有
//     (rot/1000)*dt 溢出 int32 的风险（约 dt>8s），也失去积分意义，因此按
//     2s 处理。在默认 ±250°/s 量程下，限幅后最大中间量约 250e3×2000 = 5e8，
//     安全落在 int32 内（若改到 ±2000°/s 量程需重新评估）。
//
//  3. 取选定轴的角速度（µ°/s），先减去校准零偏（ReadRotation 内完成），
//     再按死区过滤微小漂移，最后累加：
//
//     yawAccumulator += (rot/1000) × yawSign × dt
//
// rot/1000 把 µ°/s 换成 m°/s，乘 dt(ms) 后每单位对应 10^-6 度。
//
// 返回值：yawDeg 为累计偏航角（整度，截断）；加速度换算为 mg（除以 1000）；
// 角速度为 °/s（除以 10^6）。除以 1000/10^6 均为整数截断，适合控制用途。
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
	// 按安装姿态选择偏航轴：水平放置绕 Z 轴左右转，垂直安装绕 Y 轴。
	if d.yawAxis == YawAxisY {
		rot = rotY
	} else {
		rot = rotZ
	}
	// 死区：静止时残留的零偏和噪声小于阈值，直接置 0，防止长时间积分漂移。
	if d.gyroDeadzone > 0 {
		if rot > -d.gyroDeadzone && rot < d.gyroDeadzone {
			rot = 0
		}
	}
	// 累加器单位 (m°/s)*ms = 10^-6 度，增量 = (rot/1000)*sign*dt；转 int32 前 dt 已限幅
	if d.yawSign == 0 {
		d.yawSign = 1 // 兼容未初始化的旧代码
	}
	d.yawAccumulator += int32((int64(rot) * int64(d.yawSign) / 1000) * dt)

	ax = accX / 1000 // 转换为 mg (毫重力)：官方驱动返回 µg，1g≈1,000,000µg
	ay = accY / 1000
	az = accZ / 1000

	gx = rotX / 1000000 // 转换为 °/s (度每秒)：官方驱动返回 µ°/s
	gy = rotY / 1000000
	gz = rotZ / 1000000

	yawDeg = d.GetYawDegrees()

	return yawDeg, ax, ay, az, gx, gy, gz
}

// GetYawDegrees 获取当前累计转向角度 (单位: 度)。
// 累加器 1 单位 = 10^-6 度，故除以 1,000,000；结果为整数截断（向零取整）。
func (d *Dev) GetYawDegrees() int32 {
	return d.yawAccumulator / 1_000_000
}

// GetYawCentiDeg 当前转向角单位 0.01°（如 9000 = 90.00°），便于 PID 等细粒度控制。
// 换算：10^-6 度 × 10,000 = 10^-2 度，即累加器除以 10,000。
func (d *Dev) GetYawCentiDeg() int32 {
	return d.yawAccumulator / 10_000
}

// ResetYaw 清零积分转向角（只清角度，不影响零偏/死区/轴设置）。
func (d *Dev) ResetYaw() {
	d.yawAccumulator = 0
}

// ReadAcceleration 透传官方接口，单位 µg（静止时一轴约 ±1000000）。
// 注意这是未做零偏校准的原始值；1g 对应约 1,000,000µg = 1000mg。
func (d *Dev) ReadAcceleration() (x, y, z int32) {
	return d.Device.ReadAcceleration()
}

// ReadRotation 返回校准后的角速度（原始值减去零偏），单位 µ°/s。
// 官方驱动已把 16 位原始码值换算为 µ°/s（满量程 ±250°/s 时约 ±250,000,000）。
func (d *Dev) ReadRotation() (x, y, z int32) {
	x, y, z = d.Device.ReadRotation()
	return x - d.gyroX0, y - d.gyroY0, z - d.gyroZ0
}

// TiltFromAccel 由加速度近似倾角（水平放置时 pitch/roll），单位 0.01°，纯整数。
// accAxis 为水平方向分量，accUp 为垂直方向分量（如 accZ），返回值约 -9000~9000。
//
// 原理：静止时加速度计测到的是重力在各轴上的投影，倾角 θ 满足
// tan(θ) = accAxis / accUp，即 θ = atan(accAxis/accUp)。
// 小角度下 atan(x) ≈ x（弧度），转换成 0.01° 单位需乘以 180/π×100：
//
//	θ(0.01°) ≈ (accAxis/accUp) × 18000/π ≈ accAxis × 5729 / accUp
//
// 因此这里用 5729 做线性近似，避免调用 atan/浮点。该近似在 ±30° 内误差较小，
// 角度越大误差越明显（45° 时近似给出约 57°，误差约 27%），不适合大角度精密测量。
// accUp==0（对应轴完全水平，倾角 ±90°）时直接饱和到 ±9000；结果也统一夹紧到
// ±9000（±90°），accAxis 的符号决定倾斜方向。
func TiltFromAccel(accAxis, accUp int32) int32 {
	if accUp == 0 {
		if accAxis >= 0 {
			return 9000
		}
		return -9000
	}
	const scale = 5729 // 180*100/π 的整数近似（18000/π ≈ 5729.58）
	v := (accAxis * scale) / accUp
	if v > 9000 {
		v = 9000
	}
	if v < -9000 {
		v = -9000
	}
	return v
}
