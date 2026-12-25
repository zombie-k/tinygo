// Package mpu6050 通过 I2C 驱动 MPU6050 陀螺仪并实现纯 32 位零软除偏航角积分。
//
// 相比 14B 全六轴读取的优化与 STM32F103 硬件兼容性：
//   - 运行态 UpdateAt 与校准均使用 6 字节三轴陀螺突发读（GYRO_XOUT_H..GYRO_ZOUT_L，0x43..0x48），
//     400 kHz 下总线占用约 200 µs（仍省去未消费的 8B 加速度/温度），同时彻底规避 TinyGo
//     machine_stm32_i2c_reva.go 在 len(r)==2 分支先清 ACK 再置 POS 导致的 STM32F103 2B 读超时与 BUSY 锁死；
//   - 偏航积分使用双 int32 精确分裂累加器（yawCentiDeg + yawFrac，单位 0.01° 与 1/65536 × 0.01°），
//     利用 ±250°/s 灵敏度 32768/250 LSB/(°/s) 的精确 2^16 分母，全程仅需 int32 乘法与移位，
//     零 64 位软除法（__aeabi_ldivmod）、零截断漂移、覆盖 ±59,652 圈、热路径零堆分配。
package mpu6050

import (
	"time"

	"tinygo.org/x/drivers"
)

// ADDRESS 是 MPU6050 默认 7 位 I2C 地址。
const ADDRESS uint16 = 0x68

const (
	SMPLRT_DIV   = 0x19 // 采样分频：SampleRate = 1kHz / (1 + SMPLRT_DIV)
	CONFIG       = 0x1A // DLPF 低通配置
	GYRO_CONFIG  = 0x1B // 0x00 = ±250 °/s（灵敏度 131.072 = 32768/250 LSB/(°/s)）
	ACCEL_CONFIG = 0x1C // 0x00 = ±2 g
	GYRO_XOUT_H  = 0x43 // 陀螺 X 高字节（0x43..0x48 连续 6 字节为 X/Y/Z）
	GYRO_YOUT_H  = 0x45 // 陀螺 Y 高字节
	GYRO_ZOUT_H  = 0x47 // 陀螺 Z 高字节
	PWR_MGMT_1   = 0x6B // 电源管理 1
	WHO_AM_I     = 0x75 // 芯片标识

	CLOCK_PLL_X  = 0x01 // X 轴陀螺 PLL 时钟源（低温漂）
	DLPF_42HZ    = 0x03 // 42 Hz 陀螺低通，抑制电机高频振动混叠
	SMPLRT_100HZ = 0x09 // 1000 / (1 + 9) = 100 Hz 输出率（适配 50 Hz 轮询）
)

const (
	// CALIBRATE_GYRO_SAMPLES 是静止零偏校准样本数（256 采样 × 2ms ≈ 0.51s）。
	CALIBRATE_GYRO_SAMPLES = 256
	// GYRO_DEADZONE_RAW 是默认陀螺死区（raw LSB）：1.5 °/s × 131.072 ≈ 197 LSB。
	GYRO_DEADZONE_RAW int32 = 197
	// maxStepDtMs 限制单步积分时间间隔上限，保证 |prevRaw+curRaw|*dtMs*25 <= 8.19e8 < MaxInt32。
	maxStepDtMs uint32 = 500
)

// 偏航积分轴枚举（按 PCB 安装朝向选择垂直地面的轴）。
const (
	YAW_AXIS_Z uint8 = 0
	YAW_AXIS_Y uint8 = 1
	YAW_AXIS_X uint8 = 2
)

// Dev 是挂在 I2C 总线上的 MPU6050 驱动句柄（固定内嵌缓冲，50Hz 热路径零堆分配）。
type Dev struct {
	bus     drivers.I2C
	address uint16

	biasRaw [3]int32 // 三轴静止零偏（索引 0=Z, 1=Y, 2=X），单位 raw LSB

	// 32 位分裂累加器：实际角度(0.01°) = yawCentiDeg + yawFrac / 65536，yawFrac ∈ [0, 65535]。
	yawCentiDeg int32
	yawFrac     int32
	yawRateCdeg int32  // 最近一拍有符号偏航角速度（0.01°/s，按 yawSign 归一化）
	lastMs      uint32 // 上一次有效积分的单调毫秒时间戳
	hasLastMs   bool
	prevRaw     int32 // 上一有效拍死区后的原始角速度（raw LSB），用于梯形积分

	deadzoneRaw int32 // 静止死区阈值（raw LSB）；0 关闭
	yawAxis     uint8 // YAW_AXIS_Z / YAW_AXIS_Y / YAW_AXIS_X
	yawSign     int32 // +1 或 -1

	reg [1]byte
	buf [6]byte

	healthy bool
}

// New 创建 MPU6050 设备并写入时钟/低通/量程配置；I2C 失败返回错误。
func New(bus drivers.I2C) (*Dev, error) {
	d := &Dev{
		bus:         bus,
		address:     ADDRESS,
		deadzoneRaw: GYRO_DEADZONE_RAW,
		yawAxis:     YAW_AXIS_Z,
		yawSign:     1,
	}
	if err := d.configure(); err != nil {
		return nil, err
	}
	return d, nil
}

func (d *Dev) configure() error {
	// 先写 PWR_MGMT_1 唤醒并切换至 X 轴陀螺 PLL，短暂等待内部时钟稳定后再写其余配置寄存器。
	wake := [2]byte{PWR_MGMT_1, CLOCK_PLL_X}
	if err := d.bus.Tx(d.address, wake[:], nil); err != nil {
		return err
	}
	time.Sleep(10 * time.Millisecond)

	initRegs := [4][2]byte{
		{CONFIG, DLPF_42HZ},
		{SMPLRT_DIV, SMPLRT_100HZ},
		{GYRO_CONFIG, 0x00},
		{ACCEL_CONFIG, 0x00},
	}
	for i := range initRegs {
		if err := d.bus.Tx(d.address, initRegs[i][:], nil); err != nil {
			return err
		}
	}
	return nil
}

// WhoAmI 读取 WHO_AM_I (0x75) 寄存器。
func (d *Dev) WhoAmI() (byte, error) {
	var out [1]byte
	d.reg[0] = WHO_AM_I
	if err := d.bus.Tx(d.address, d.reg[:], out[:]); err != nil {
		return 0, err
	}
	return out[0], nil
}

// SetYawAxis 设置偏航积分轴与方向符号（+1/-1；非负归一为 +1）。
// 统一符号约定：配置后的 GetYawCentiDeg 在车体逆时针（左转 CCW）时递增为正。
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

// SetDeadzoneRaw 配置陀螺静止死区（raw LSB，0 表示关闭，主要用于标定与单测）。
func (d *Dev) SetDeadzoneRaw(raw int32) {
	if raw < 0 {
		raw = 0
	}
	d.deadzoneRaw = raw
}

func be16(hi, lo byte) int16 {
	return int16(uint16(hi)<<8 | uint16(lo))
}

// ReadGyro6 执行 6 字节三轴陀螺突发读（0x43..0x48），返回原始 int16 (gx, gy, gz)。
func (d *Dev) ReadGyro6() (gx, gy, gz int16, err error) {
	d.reg[0] = GYRO_XOUT_H
	if err = d.bus.Tx(d.address, d.reg[:], d.buf[:6]); err != nil {
		d.healthy = false
		return 0, 0, 0, err
	}
	d.healthy = true
	return be16(d.buf[0], d.buf[1]), be16(d.buf[2], d.buf[3]), be16(d.buf[4], d.buf[5]), nil
}

// readYawAxis 通过 6 字节三轴陀螺突发读（0x43..0x48）读取当前偏航轴原始角速度。
// STM32F103 TinyGo machine.I2C.Tx 的 len(r)==2 分支存在 POS/ACK 时序缺陷，会导致 BTF 超时且不发 STOP
// 锁死 I2C1；使用 6B 突发读走 N>=3 路径（400 kHz 下 ~200 µs），零堆分配且完全避开 2B 读硬件坑。
func (d *Dev) readYawAxis() (int32, error) {
	gx, gy, gz, err := d.ReadGyro6()
	if err != nil {
		return 0, err
	}
	switch d.yawAxis {
	case YAW_AXIS_X:
		return int32(gx), nil
	case YAW_AXIS_Y:
		return int32(gy), nil
	default:
		return int32(gz), nil
	}
}

// Calibrate 采集 256 次静止三轴陀螺样本求零偏并清零偏航积分（运行期间车体必须静止）。
func (d *Dev) Calibrate() {
	d.calibrateWithDelay(2 * time.Millisecond)
}

// calibrateWithDelay 支持测试传入 0 延时完成快速确定性校准。
func (d *Dev) calibrateWithDelay(stepDelay time.Duration) {
	var sumX, sumY, sumZ, n int32
	for i := 0; i < CALIBRATE_GYRO_SAMPLES; i++ {
		gx, gy, gz, err := d.ReadGyro6()
		if err == nil {
			sumX += int32(gx)
			sumY += int32(gy)
			sumZ += int32(gz)
			n++
		}
		if stepDelay > 0 {
			time.Sleep(stepDelay)
		}
	}
	if n < 16 {
		d.healthy = false
		return
	}
	d.biasRaw[YAW_AXIS_X] = roundDiv32(sumX, n)
	d.biasRaw[YAW_AXIS_Y] = roundDiv32(sumY, n)
	d.biasRaw[YAW_AXIS_Z] = roundDiv32(sumZ, n)
	d.yawCentiDeg = 0
	d.yawFrac = 0
	d.yawRateCdeg = 0
	d.prevRaw = 0
	d.hasLastMs = false
	d.healthy = true
}

func roundDiv32(sum, n int32) int32 {
	if sum >= 0 {
		return (sum + n/2) / n
	}
	return (sum - n/2) / n
}

// UpdateAt 使用单调毫秒时间戳 nowMs 执行一次 6B 陀螺突发读与纯 32 位梯形偏航积分，
// 返回当前偏航角（0.01°，CCW 为正）。零堆分配、零 64 位软除法。
func (d *Dev) UpdateAt(nowMs uint32) int32 {
	raw, err := d.readYawAxis()
	if err != nil {
		// 读失败时断开时间基线，避免总线恢复首帧把断联时长乘到角速度引起航向跳变。
		d.hasLastMs = false
		d.prevRaw = 0
		d.yawRateCdeg = 0
		return d.GetYawCentiDeg()
	}

	rot := raw - d.biasRaw[d.yawAxis]
	if d.deadzoneRaw > 0 && rot > -d.deadzoneRaw && rot < d.deadzoneRaw {
		rot = 0
	}

	// 即时角速度（0.01°/s）：rot * sign * 25000 / 32768 = (rot * sign * 12500) >> 14。
	// |rot| <= 32767 -> |rot*12500| <= 4.10e8 < MaxInt32，零除法、零溢出。
	d.yawRateCdeg = (rot * d.yawSign * 12500) >> 14

	if !d.hasLastMs {
		d.lastMs = nowMs
		d.prevRaw = rot
		d.hasLastMs = true
		return d.GetYawCentiDeg()
	}

	dtMs := nowMs - d.lastMs
	if dtMs == 0 {
		return d.GetYawCentiDeg()
	}
	if dtMs > maxStepDtMs {
		dtMs = maxStepDtMs
	}
	d.lastMs = nowMs

	// 梯形积分：avgRaw * dtMs * 25000 / (32768 * 1000) = (prevRaw + rot) * dtMs * 25 / 65536 (cdeg)。
	// |prevRaw + rot| <= 65534，dtMs <= 500 -> |deltaFrac| <= 819,175,000 << MaxInt32。
	deltaFrac := (d.prevRaw + rot) * d.yawSign * int32(dtMs) * 25
	d.prevRaw = rot

	sum := d.yawFrac + deltaFrac
	whole := sum >> 16
	d.yawFrac = sum - (whole << 16)
	d.yawCentiDeg = satAddInt32(d.yawCentiDeg, whole)
	return d.GetYawCentiDeg()
}

// GetYawCentiDeg 返回累计偏航角（0.01°，四舍五入至最近 0.01°）。
func (d *Dev) GetYawCentiDeg() int32 {
	if d.yawFrac >= 32768 {
		return satAddInt32(d.yawCentiDeg, 1)
	}
	return d.yawCentiDeg
}

// YawRateCentiDegPerSec 返回最近一拍的有符号偏航角速度（0.01°/s，CCW 为正）。
func (d *Dev) YawRateCentiDegPerSec() int32 {
	return d.yawRateCdeg
}

// ResetYaw 清零偏航角积分器并重置基线（下一拍重新建立时间基线，不把旧间隔乘入新积分）。
func (d *Dev) ResetYaw() {
	d.yawCentiDeg = 0
	d.yawFrac = 0
	d.yawRateCdeg = 0
	d.prevRaw = 0
	d.hasLastMs = false
}

// Healthy 报告最近一次传感读取或校准是否成功。
func (d *Dev) Healthy() bool {
	return d.healthy
}

func satAddInt32(a, b int32) int32 {
	const (
		maxInt32 = 1<<31 - 1
		minInt32 = -1 << 31
	)
	if b > 0 && a > maxInt32-b {
		return maxInt32
	}
	if b < 0 && a < minInt32-b {
		return minInt32
	}
	return a + b
}
