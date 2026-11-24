// quaternion.go 在 mpu6050 包内实现与官方 DMP 等效的软件四元数融合：
// 使用陀螺仪积分 + 加速度计倾斜修正（梯度下降），输出与 DMP 相同的 Q30 四元数格式，
// 便于用 YawCentiDegFromQuat 等得到偏航角。全程定点运算，适合无 FPU 的 MCU。

package mpu6050

import (
	"time"
)

// ========== 四元数相关常量（与 DMP 输出格式一致）==========

// QUAT_SCALE 四元数 Q30 定点缩放：真实值 = 存储值 / QUAT_SCALE，与 mpu6050dmp 的 QUAT_SCALE 一致。
const QUAT_SCALE = 16384

// 角速度单位换算：陀螺 ReadRotation 返回 µ°/s，1 rad/s = (180/π)*1e6 µ°/s ≈ 57.2958e6。
// 为在定点运算中表示 rad/s，使用缩放：omega_fp = (µ°/s * 1144) / 1e6，则 omega_fp 约等于 rad/s * 65536。
// 推导：rad/s = µ°/s * π/(180e6)，若用 2^16 放大则 65536*π/(180e6) ≈ 1144/1e6。
const (
	GYRO_TO_RAD_S_NUM = 1144 // 分子：µ°/s * 1144 / 1e6 ≈ rad/s * 65536
	GYRO_TO_RAD_S_DEN = 1_000_000
	OMEGA_SCALE_SHIFT = 16 // omega 使用 2^16 缩放，便于与 Q30 四元数运算
)

// 陀螺积分尺度：dq = 0.5 * (q⊗ω) * dt，其中 prod=(q⊗ω) 为 Q30*2^16 量级，
// 故 dq_q30 = (prod * dt_ms) / (1000 * 2 * 65536) = (prod * dt_ms) / GYRO_INTEGRAL_DEN。
const GYRO_INTEGRAL_DEN = 131072000

// beta 为梯度下降修正增益（相当于 Madgwick 的 β）。越大则加速度修正越强、响应越快，但噪声更敏感。
// 典型值 0.1 左右；定点下用 QUAT_SCALE 的分数，此处约 0.1*16384 ≈ 1638。
const QUAT_BETA = 1638

// InitQuaternion 将内部四元数设为单位四元数（无旋转）：q = (1, 0, 0, 0)。
// 使用前调用一次；若设备已水平静止，也可在 Calibrate 之后调用。
func (d *Dev) InitQuaternion() {
	d.q0 = QUAT_SCALE
	d.q1 = 0
	d.q2 = 0
	d.q3 = 0
	d.quatTime = time.Time{}
}

// UpdateQuaternion 执行一步四元数融合：先按陀螺积分预测，再用加速度计做倾斜修正并归一化。
// 应周期性调用（建议 10–50 ms 间隔）。内部会读取校准后的陀螺与原始加速度。
//
// 公式与逻辑简述：
//
//  1. 陀螺预测（四元数微分方程）
//     四元数对时间的导数为：dq/dt = (1/2) * q ⊗ ω
//     其中 ω = [0, ωx, ωy, ωz] 为角速度（rad/s）构成的纯四元数，⊗ 为四元数乘法。
//     离散形式：q_pred = q + (1/2) * (q ⊗ ω) * dt
//     展开（q = [q0,q1,q2,q3]，ω = [0,wx,wy,wz]）：
//     (q⊗ω)_0 = -q1*wx - q2*wy - q3*wz
//     (q⊗ω)_1 =  q0*wx + q2*wz - q3*wy
//     (q⊗ω)_2 =  q0*wy - q1*wz + q3*wx
//     (q⊗ω)_3 =  q0*wz + q1*wy - q2*wx
//
//  2. 加速度修正（梯度下降，类似 Madgwick 的 IMU 更新）
//     静止时加速度计测量值为物体坐标系下的重力方向。用当前四元数将“参考重力 (0,0,1)”转到物体系，
//     得到“预测重力” f；与实测加速度 a 做叉积得到误差方向，再对四元数做梯度下降修正。
//     预测重力（由四元数旋转 (0,0,1) 得到）：
//     fx = 2*(q1*q3 - q0*q2)
//     fy = 2*(q0*q1 + q2*q3)
//     fz = q0^2 - q1^2 - q2^2 + q3^2
//     误差向量（叉积）：∇ = a × f，再转为对四元数的梯度并乘以 beta 得到修正量。
func (d *Dev) UpdateQuaternion() {
	now := time.Now()
	if d.quatTime.IsZero() {
		d.quatTime = now
		return
	}
	dtMs := now.Sub(d.quatTime).Milliseconds()
	if dtMs <= 0 {
		return
	}
	const maxDtMs int64 = 200
	if dtMs > maxDtMs {
		dtMs = maxDtMs
	}
	d.quatTime = now

	// ----- 1. 读取传感器（校准后陀螺、原始加速度）-----
	gx, gy, gz := d.ReadRotation()            // 单位 µ°/s
	ax, ay, az := d.Device.ReadAcceleration() // 单位 µg，未校准

	// ----- 2. 将角速度转为 rad/s 的定点表示（约 rad_s * 2^16）-----
	// omega_i = (µ°/s * 1144) / 1e6，存为 int32，即约 rad/s * 65536
	wx := int32((int64(gx) * int64(GYRO_TO_RAD_S_NUM)) / int64(GYRO_TO_RAD_S_DEN))
	wy := int32((int64(gy) * int64(GYRO_TO_RAD_S_NUM)) / int64(GYRO_TO_RAD_S_DEN))
	wz := int32((int64(gz) * int64(GYRO_TO_RAD_S_NUM)) / int64(GYRO_TO_RAD_S_DEN))

	// ----- 3. 陀螺预测：dq = 0.5 * (q ⊗ ω) * dt，q_pred = q + dq -----
	// 四元数乘法 (q⊗ω)：ω = [0,wx,wy,wz]，乘积尺度为 Q30 * (rad/s*2^16) = 2^30 量级
	q0, q1, q2, q3 := d.q0, d.q1, d.q2, d.q3
	prod0 := int64(-q1)*int64(wx) + int64(-q2)*int64(wy) + int64(-q3)*int64(wz)
	prod1 := int64(q0)*int64(wx) + int64(q2)*int64(wz) + int64(-q3)*int64(wy)
	prod2 := int64(q0)*int64(wy) + int64(-q1)*int64(wz) + int64(q3)*int64(wx)
	prod3 := int64(q0)*int64(wz) + int64(q1)*int64(wy) + int64(-q2)*int64(wx)
	// dq_q30 = (prod * 0.5 * dt_sec) / 65536；即 (prod * dt_ms) / (1000*2*65536) = (prod * dt_ms) / GYRO_INTEGRAL_DEN
	dq0 := int32((prod0 * int64(dtMs)) / GYRO_INTEGRAL_DEN)
	dq1 := int32((prod1 * int64(dtMs)) / GYRO_INTEGRAL_DEN)
	dq2 := int32((prod2 * int64(dtMs)) / GYRO_INTEGRAL_DEN)
	dq3 := int32((prod3 * int64(dtMs)) / GYRO_INTEGRAL_DEN)
	q0 += dq0
	q1 += dq1
	q2 += dq2
	q3 += dq3

	// ----- 4. 加速度修正：预测重力 f，与实测 a 做梯度下降 -----
	// 预测重力（单位系与 Q30 一致）：f = 旋转(0,0,1) 后约在 Q30*2 量级
	fx := 2 * (q1*q3 - q0*q2)
	fy := 2 * (q0*q1 + q2*q3)
	fz := q0*q0 - q1*q1 - q2*q2 + q3*q3
	// 实测加速度（缩小到与 f 同量级）：a 约 ±1e6，右移使约 ±QUAT_SCALE
	axs := int32(ax >> 6)
	ays := int32(ay >> 6)
	azs := int32(az >> 6)
	// 误差向量（叉积）∇ = a × f，用于梯度下降
	ex := ays*fz - azs*fy
	ey := azs*fx - axs*fz
	ez := axs*fy - ays*fx
	// 梯度步：修正量 ≈ beta * ∇（定点下右移保持尺度）；加在 q 的向量部分，q0 由归一化保证
	q1 += (QUAT_BETA * ex) >> 20
	q2 += (QUAT_BETA * ey) >> 20
	q3 += (QUAT_BETA * ez) >> 20

	// ----- 5. 归一化：q := q / |q|，保持 Q30 尺度 -----
	normSq := int64(q0)*int64(q0) + int64(q1)*int64(q1) + int64(q2)*int64(q2) + int64(q3)*int64(q3)
	if normSq == 0 {
		d.q0, d.q1, d.q2, d.q3 = QUAT_SCALE, 0, 0, 0
		return
	}
	// 牛顿法求 sqrt(normSq)：x_{n+1} = (x_n + normSq/x_n)/2；初值取 1<<(比特半长) 近似
	x := int64(1)
	for t := normSq; t != 0; t >>= 2 {
		x <<= 1
	}
	if x <= 0 {
		x = 1
	}
	for i := 0; i < 10; i++ {
		x = (x + normSq/x) >> 1
	}
	if x == 0 {
		x = 1
	}
	// q_norm = q * (QUAT_SCALE / x)，定点：scale = (QUAT_SCALE << 16) / x，再 (q * scale) >> 16
	scale := (int64(QUAT_SCALE) << 16) / x
	d.q0 = int32((int64(q0) * scale) >> 16)
	d.q1 = int32((int64(q1) * scale) >> 16)
	d.q2 = int32((int64(q2) * scale) >> 16)
	d.q3 = int32((int64(q3) * scale) >> 16)
	// 防止溢出：若超出 int16 范围则裁剪（与 GetQuaternionInt16 一致）
	const maxQ = int32(QUAT_SCALE)
	const minQ = -int32(QUAT_SCALE)
	if d.q0 > maxQ {
		d.q0 = maxQ
	}
	if d.q0 < minQ {
		d.q0 = minQ
	}
	if d.q1 > maxQ {
		d.q1 = maxQ
	}
	if d.q1 < minQ {
		d.q1 = minQ
	}
	if d.q2 > maxQ {
		d.q2 = maxQ
	}
	if d.q2 < minQ {
		d.q2 = minQ
	}
	if d.q3 > maxQ {
		d.q3 = maxQ
	}
	if d.q3 < minQ {
		d.q3 = minQ
	}
}

// GetQuaternionInt16 返回当前四元数，格式与 DMP 一致：int16，Q30（真实值 = 返回值/QUAT_SCALE）。
// 可与 mpu6050dmp.YawCentiDegFromQuat 或本包的 YawCentiDegFromQuat 配合使用。
func (d *Dev) GetQuaternionInt16() (w, x, y, z int16) {
	return int16(d.q0), int16(d.q1), int16(d.q2), int16(d.q3)
}

// YawCentiDegFromQuat 由 int16 四元数（Q30）计算偏航角 yaw，单位 0.01°（-18000~18000 表示 -180°~180°）。
// 公式（与 DMP 一致）：yaw = atan2(2*(qx*qy - qw*qz), 2*(qw^2 + qx^2) - 1)。
// 纯 int32 运算，无浮点。
func YawCentiDegFromQuat(w, x, y, z int16) int32 {
	qw := int32(w)
	qx := int32(x)
	qy := int32(y)
	qz := int32(z)
	num := 2 * (qx*qy - qw*qz)
	den := 2*(qw*qw+qx*qx) - int32(QUAT_SCALE)*int32(QUAT_SCALE)
	if den == 0 {
		if num >= 0 {
			return 9000
		}
		return -9000
	}
	return atan2CentiDeg(num, den)
}

// atan2CentiDeg 整数近似 atan2(y, x)，返回值单位 0.01°。
func atan2CentiDeg(y, x int32) int32 {
	negY := y < 0
	negX := x < 0
	if y < 0 {
		y = -y
	}
	if x < 0 {
		x = -x
	}
	u, v := y, x
	quadrant := 0
	if u > v {
		u, v = v, u
		quadrant = 1
	}
	if v == 0 {
		v = 1
	}
	base := int32((4500 * uint32(u)) / uint32(v))
	if base > 4500 {
		base = 4500
	}
	if quadrant == 1 {
		base = 9000 - base
	}
	if negX && !negY {
		base = 18000 - base
	} else if negX && negY {
		base = 18000 + base
	} else if !negX && negY {
		base = 36000 - base
	}
	if base > 18000 {
		base -= 36000
	}
	return base
}
