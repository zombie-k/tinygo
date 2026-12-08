// Package mpu6050 通过 I²C 驱动 MPU6050 六轴传感器，并把选定陀螺轴积分成 yaw。
// 硬件接口：7 位地址 0x68，PWR_MGMT_1 写 0x01（CLOCK_PLL_X）选择 X 轴陀螺 PLL 并唤醒；
// 显式写入 GYRO_CONFIG=0x00（±250 °/s，131.072 LSB/(°/s)）与 ACCEL_CONFIG=0x00（±2 g，16384 LSB/g），
// 防止 MCU 热重启后残留前次量程配置。
// 时序：一次从 0x3B 起突发读 14 字节（三轴加速度+温度+三轴陀螺），保证同一
// 采样帧；内部单位 µg 和 µ°/s，yaw 累加器 1e-6°，对外 0.01°。
// 校准：Calibrate 取 256 次静止样本均值作零偏；积分时用 1.5 °/s 死区。
// 边界：首次 Update 只读不积分；失败读清零轴值、保留 yaw；Healthy 表示最近
// 一次读或校准是否成功；int64 累加避免旧版 int32 几圈就溢出，对外输出则夹
// 到 int32 范围而不是回绕。
package mpu6050

import (
	"math"
	"time"

	"tinygo.org/x/drivers"
)

// MPU6050 的 7 位 I²C 地址（与 tinygo.org/x/drivers/mpu6050 一致）。
const ADDRESS uint16 = 0x68

// 寄存器地址风格对齐官方 drivers/mpu6050/registers.go。
// 本文件只真正读写其中少数几个；其余列出便于对照数据手册。
const (
	SMPLRT_DIV      = 0x19 // 采样率分频器：SampleRate = GyroODR(1kHz) / (1 + SMPLRT_DIV)
	CONFIG          = 0x1A // DLPF 低通滤波器配置（bit2..0）
	GYRO_CONFIG     = 0x1B // 陀螺量程配置（0x00 = ±250 °/s）
	ACCEL_CONFIG    = 0x1C // 加速度量程配置（0x00 = ±2 g）
	ACCEL_XOUT_H    = 0x3B // Accel X out (high); burst 14B through gyro Z
	ACCEL_XOUT_L    = 0x3C
	GYRO_XOUT_H     = 0x43 // Gyro X out (high)
	SIGNAL_PATH_RES = 0x68 // Signal path reset
	USER_CTRL       = 0x6A // User control
	PWR_MGMT_1      = 0x6B // Power Management 1
	PWR_MGMT_2      = 0x6C // Power Management 2
	FIFO_COUNTH     = 0x72 // FIFO count registers (high bits)
	FIFO_COUNTL     = 0x73 // FIFO count registers (low bits)
	FIFO_R_W        = 0x74 // FIFO read/write
	WHO_AM_I        = 0x75 // Who am I

	CLOCK_INTERNAL = 0x00 // 内部 8 MHz RC 振荡器
	CLOCK_PLL_X    = 0x01 // X 轴陀螺 PLL 时钟源（数据手册推荐，比内部 RC 温漂更低）
	DLPF_42HZ      = 0x03 // DLPF_CFG=3：陀螺 42 Hz / 加速度 44 Hz 低通，1 kHz 内采，抑制电机高频振动混叠
	SMPLRT_100HZ   = 0x09 // 1000 / (1 + 9) = 100 Hz 输出率（适配 50 Hz / 20 ms 轮询）
)

// CALIBRATE_GYRO_SAMPLES 是 Calibrate 用来求陀螺零偏的静止样本数。
const CALIBRATE_GYRO_SAMPLES = 256

// GYRO_DEADZONE_DEFAULT 是积分时滤除微小角速度的死区，单位 µ°/s：
// 1.5 °/s = 1,500,000。
const GYRO_DEADZONE_DEFAULT int32 = 1500000

// YAW_AXIS_Z、YAW_AXIS_Y、YAW_AXIS_X 选择 yaw 积分轴：
// 水平放置用 Z；竖直安装按模块丝印朝向选 Y 或 X（哪个轴垂直地面就选哪个）。
const (
	YAW_AXIS_Z = 0
	YAW_AXIS_Y = 1
	YAW_AXIS_X = 2
)

// Dev 是挂在一条 I²C 总线上的 MPU6050。
type Dev struct {
	bus     drivers.I2C
	address uint16

	gyroX0 int32 // 陀螺 X 零偏，单位 µ°/s
	gyroY0 int32 // 陀螺 Y 零偏，单位 µ°/s
	gyroZ0 int32 // 陀螺 Z 零偏，单位 µ°/s

	// yawAccumulator 的单位是 (m°/s)*ms，即 1e-6 °。用 int64 保存，长时间
	// 运行不会像旧版 int32 那样转几圈就溢出。
	yawAccumulator int64
	lastTime       time.Time
	prevRot        int32 // 上一有效拍的死区后角速度（µ°/s），用于梯形积分
	hasPrevRot     bool

	// reg 是寄存器读的 1 字节命令缓冲，复用以避免每次采样都新建切片产生
	// 堆分配；I²C 事务是同步的，返回后即可再次改写。
	reg [1]byte

	gyroDeadzone int32 // 单位 µ°/s；0 表示关闭死区

	yawAxis uint8 // YAW_AXIS_Z 或 YAW_AXIS_Y
	yawSign int32 // 1 或 -1

	healthy bool // 最近一次传感器读取或校准是否成功
}

// New 创建设备并写入初始配置。配置失败时返回错误而不是半初始化的设备，
// 调用方可以据此在没有 IMU 的情况下继续运行。
func New(bus drivers.I2C) (*Dev, error) {
	d := &Dev{
		bus:          bus,
		address:      ADDRESS,
		gyroDeadzone: GYRO_DEADZONE_DEFAULT,
		yawAxis:      YAW_AXIS_Z,
		yawSign:      1,
	}
	if err := d.configure(); err != nil {
		return nil, err
	}
	return d, nil
}

// configure 唤醒设备并配置推荐 PLL 时钟源、42 Hz 数字低通滤波、100 Hz 采样率，
// 并显式写入默认量程（±250 °/s 与 ±2 g），避免 MCU 热重启时残留旧量程。
func (d *Dev) configure() error {
	if err := d.bus.Tx(d.address, []byte{PWR_MGMT_1, CLOCK_PLL_X}, nil); err != nil {
		return err
	}
	if err := d.bus.Tx(d.address, []byte{CONFIG, DLPF_42HZ}, nil); err != nil {
		return err
	}
	if err := d.bus.Tx(d.address, []byte{SMPLRT_DIV, SMPLRT_100HZ}, nil); err != nil {
		return err
	}
	if err := d.bus.Tx(d.address, []byte{GYRO_CONFIG, 0x00}, nil); err != nil {
		return err
	}
	return d.bus.Tx(d.address, []byte{ACCEL_CONFIG, 0x00}, nil)
}

// WhoAmI 读取 WHO_AM_I (0x75) 寄存器，供诊断自检使用（原装芯片为 0x68，部分兼容片为 0x70/0x98）。
func (d *Dev) WhoAmI() (byte, error) {
	var out [1]byte
	d.reg[0] = WHO_AM_I
	if err := d.bus.Tx(d.address, d.reg[:], out[:]); err != nil {
		return 0, err
	}
	return out[0], nil
}

// sample 是一次突发读得到的加速度与角速度。
// 加速度单位 µg，角速度单位 µ°/s。
type sample struct {
	ax, ay, az int32
	gx, gy, gz int32
}

// readSample 用一次 I²C 事务读完六轴并更新 Healthy。
// 缓冲区布局：0-1 ax，2-3 ay，4-5 az，6-7 温度，8-9 gx，10-11 gy，12-13 gz，
// 均为大端有符号 16 位。
func (d *Dev) readSample() (sample, error) {
	var s sample
	var buf [14]byte // accel X/Y/Z、温度、gyro X/Y/Z
	// 复用 Dev 里的 1 字节缓冲，避免每个采样点都分配一个 []byte{...}。
	d.reg[0] = ACCEL_XOUT_H
	if err := d.bus.Tx(d.address, d.reg[:], buf[:]); err != nil {
		d.healthy = false
		return s, err
	}
	d.healthy = true

	// 加速度：raw * 15625 / 256 µg = raw * 61.035 µg，
	// 等价于 raw * 1000 / 16384 mg（16384 LSB/g）。
	// raw 最大 32767，raw*15625 ≈ 5.1e8，仍在 int32 范围内。
	s.ax = int32(be16(buf[0], buf[1])) * 15625 / 256
	s.ay = int32(be16(buf[2], buf[3])) * 15625 / 256
	s.az = int32(be16(buf[4], buf[5])) * 15625 / 256
	// 陀螺：raw * 15625000 / 2048 µ°/s = raw * 7629.3945 µ°/s（使用 int64 避免中间截断误差与 int32 溢出）。
	// ±250 °/s 档的灵敏度是 131.072 LSB/(°/s)，其倒数正好是 7629.3945 µ°/s。
	s.gx = int32(int64(be16(buf[8], buf[9])) * 15625000 / 2048)
	s.gy = int32(int64(be16(buf[10], buf[11])) * 15625000 / 2048)
	s.gz = int32(int64(be16(buf[12], buf[13])) * 15625000 / 2048)
	return s, nil
}

// be16 把大端高/低字节拼成有符号 16 位；转 int16 即按补码解释符号位。
func be16(hi, lo byte) int16 {
	return int16(uint16(hi)<<8 | uint16(lo))
}

// SetYawAxis 选择用于 yaw 积分的陀螺轴与符号。
// 水平放置用 YAW_AXIS_Z；竖直安装且转向相反时通常用 YAW_AXIS_Y 加 sign=-1。
// 非 YAW_AXIS_Y 的轴值都归一为 Z，sign 非负归一为 +1。
func (d *Dev) SetYawAxis(axis uint8, sign int32) {
	switch axis {
	case YAW_AXIS_X:
		d.yawAxis = YAW_AXIS_X
	case YAW_AXIS_Y:
		d.yawAxis = YAW_AXIS_Y
	default:
		d.yawAxis = YAW_AXIS_Z
	}
	if sign < 0 {
		d.yawSign = -1
	} else {
		d.yawSign = 1
	}
}

// Calibrate 把静止时的陀螺样本均值写入零偏，并清零 yaw 累加器。
// 运行期间小车必须完全静止；失败的样本被跳过，若一次都没成功则保持
// Healthy=false。函数不打印任何内容，适合放在启动自检里。
func (d *Dev) Calibrate() {
	var sumX, sumY, sumZ int64
	var n int64
	for i := 0; i < CALIBRATE_GYRO_SAMPLES; i++ {
		s, err := d.readSample()
		if err != nil {
			continue
		}
		// 用 int64 求和：256 个 ~1.6e7 的样本累加会超过 int32。
		sumX += int64(s.gx)
		sumY += int64(s.gy)
		sumZ += int64(s.gz)
		n++
		// 按 2ms 间隔采样，使 256 个样本覆盖约 0.5s 独立周期，避免连续读到同一锁存值。
		time.Sleep(2 * time.Millisecond)
	}
	if n < 16 {
		d.healthy = false
		return
	}

	d.gyroX0 = int32(sumX / n)
	d.gyroY0 = int32(sumY / n)
	d.gyroZ0 = int32(sumZ / n)
	d.yawAccumulator = 0
	d.prevRot = 0
	d.hasPrevRot = false
	d.lastTime = time.Now() // 避免首次 Update 拿到一个巨大的 dt
	d.healthy = true
}

// Update 积分一步 yaw，并返回当前 yaw（整度）、加速度（mg）与角速度（°/s）。
//
// 首次调用（或校准失败后的首次调用）只读一次传感器、不积分，因为没有上一
// 次采样可构成时间步；它仍返回刚读到的轴值，并在成功时置 Healthy。之后每
// 次调用按经过的毫秒数积分。读取失败时 yaw 保持不变、七个返回值中的轴值全
// 为 0，并把 Healthy 置 false。
func (d *Dev) Update() (yawDeg, ax, ay, az, gx, gy, gz int32) {
	now := time.Now()
	s, err := d.readSample()
	if err != nil {
		// 读取失败时清除上一角速度样本与时间基线，避免 I2C 恢复首帧把断联期间的长时间间隔
		// 直接乘到当前角速度上引发航向角巨幅跳变。
		d.hasPrevRot = false
		d.lastTime = time.Time{}
		return d.yawDegrees(), 0, 0, 0, 0, 0, 0
	}

	// 没有积分基线（首次成功读）时 dtUs=0，只建立基线不积分。
	var dtUs int64
	if d.lastTime.IsZero() {
		d.lastTime = now
	} else {
		dtUs = now.Sub(d.lastTime).Microseconds()
		// 限制单步时长：主循环卡顿后不能把陈旧样本积分到无限长的时间上。
		const maxDtUs int64 = 2_000_000
		if dtUs > maxDtUs {
			dtUs = maxDtUs
		}
		if dtUs > 0 {
			d.lastTime = now
		}
	}

	rotX := s.gx - d.gyroX0
	rotY := s.gy - d.gyroY0
	rotZ := s.gz - d.gyroZ0

	rot := rotZ
	switch d.yawAxis {
	case YAW_AXIS_X:
		rot = rotX
	case YAW_AXIS_Y:
		rot = rotY
	}
	// 死区：|rot| < 1.5 °/s 时视为静止；边界值本身不滤除。
	if d.gyroDeadzone > 0 && rot > -d.gyroDeadzone && rot < d.gyroDeadzone {
		rot = 0
	}

	if dtUs > 0 {
		// 梯形积分 + 微秒级 dt：平均角速度 avgRot(µ°/s) * dtUs(µs) / 1e6 = 1e-6 °。
		// 当 rot ≈ 2.5e8 µ°/s、dtUs ≤ 2e6 µs 时，乘积 ≤ 5e14，远小于 int64 上限 9.2e18。
		avgRot := int64(rot)
		if d.hasPrevRot {
			avgRot = (int64(d.prevRot) + int64(rot)) / 2
		}
		d.yawAccumulator += avgRot * int64(d.yawSign) * dtUs / 1_000_000
	}
	d.prevRot = rot
	d.hasPrevRot = true

	// 加速度 µg→mg、角速度 µ°/s→°/s 均截断；yaw 返回整度。
	return d.yawDegrees(),
		s.ax / 1000,
		s.ay / 1000,
		s.az / 1000,
		rotX / 1_000_000,
		rotY / 1_000_000,
		rotZ / 1_000_000
}

// clampInt32 把 int64 夹到 int32 范围。直接窄化转换会按补码回绕成反号，
// 这里改成饱和截断，长时间积分超界后输出保持在 math.MinInt32..MaxInt32
// 边界值而不是跳变。
func clampInt32(v int64) int32 {
	if v > math.MaxInt32 {
		return math.MaxInt32
	}
	if v < math.MinInt32 {
		return math.MinInt32
	}
	return int32(v)
}

// yawDegrees 返回积分的整度 yaw。
// 累加器是 int64，先除 1e6 再夹到 int32：超出 ±2147483647° 时饱和输出，
// 不会回绕成反号；正常行驶远达不到该范围。
func (d *Dev) yawDegrees() int32 {
	return clampInt32(d.yawAccumulator / 1_000_000)
}

// GetYawCentiDeg 返回 0.01° 为单位的 yaw（9000 = 90.00°），与避障控制器
// 使用的单位一致。累加器先除 1e4 再夹到 int32：超出 int32 范围时饱和输出，
// 不会回绕成反号。
func (d *Dev) GetYawCentiDeg() int32 {
	return clampInt32(d.yawAccumulator / 10_000)
}

// ResetYaw 清零积分得到的 yaw，并把积分基线重置为当前时刻：下一次 Update
// 只从重置之后开始积分，不会把重置前残留的时间间隔（单步上限 2 s）乘到
// 新的 yaw 上。
func (d *Dev) ResetYaw() {
	d.yawAccumulator = 0
	d.prevRot = 0
	d.hasPrevRot = false
	d.lastTime = time.Now()
}

// Healthy 报告最近一次传感器读取或 Calibrate 是否成功。
// New 里的配置写成功不算：需要至少一次成功的 Update/Calibrate 才为 true。
func (d *Dev) Healthy() bool {
	return d.healthy
}
