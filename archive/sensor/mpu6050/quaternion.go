// quaternion.go 在 mpu6050 包内实现与官方 DMP 等效的软件四元数融合：
// 使用陀螺仪积分 + 加速度计倾斜修正（梯度下降），输出与 DMP 相同的 Q30 四元数格式，
// 便于用 YawCentiDegFromQuat 等得到偏航角。全程定点运算，适合无 FPU 的 MCU。
//
// 为什么需要融合：陀螺仪积分短期平滑但会随时间漂移；加速度计能感知重力方向、
// 长期无漂移，但运动时噪声大且无法感知绕垂直轴的旋转。两者互补——用陀螺
// 预测姿态，再用加速度计测得的重力方向做修正，即可在无 DMP 的情况下得到稳定姿态。
//
// 四元数用 4 个分量 (w,x,y,z) 表示三维旋转，相比欧拉角没有万向锁，且更新只用
// 乘加/开方，适合定点实现。本文件所有量均为整数，缩放因子见各常量说明。

package mpu6050

import (
	"time"
)

// ========== 四元数相关常量（与 DMP 输出格式一致）==========

// QuatScale 四元数 Q30 定点缩放：真实值 = 存储值 / QuatScale，与 mpu6050dmp 的 quatScale 一致。
//
// 名称沿用 DMP 的“Q30”说法：DMP 内部用 32 位 Q30（1.0 = 2^30）保存四元数，
// 对外输出时右移 16 位、截断为 int16，于是 1.0 = 2^30/2^16 = 2^14 = 16384。
// 归一化四元数各分量在 [-1,1]，对应存储值 [-16384,16384]，正好落在 int16 内。
// int16 上限 32767 约对应 2.0，裁剪时按 ±QuatScale 限制。
const QuatScale = 16384

// 角速度单位换算：陀螺 ReadRotation 返回 µ°/s，1 rad/s = (180/π)*1e6 µ°/s ≈ 57.2958e6。
// 为在定点运算中表示 rad/s，使用缩放：omega_fp = (µ°/s * 1144) / 1e6，则 omega_fp 约等于 rad/s * 65536。
// 推导：rad/s = µ°/s * π/(180e6)，若用 2^16 放大则 65536*π/(180e6) ≈ 1144/1e6。
//
// 例如 90°/s = 90,000,000 µ°/s → 90e6*1144/1e6 = 102,960 ≈ 1.5708*65536，
// 即 2^16 定点下的 π/2，与 rad/s 的换算一致（误差约 0.016%，来自 1144 的取整）。
const (
	gyroToRadSNum   = 1144 // 分子：µ°/s * 1144 / 1e6 ≈ rad/s * 65536
	gyroToRadSDen   = 1_000_000
	omegaScaleShift = 16 // omega 使用 2^16 缩放，便于与 Q30 四元数运算
)

// 陀螺积分尺度：dq = 0.5 * (q⊗ω) * dt，其中 prod=(q⊗ω) 为 Q14*2^16 = 2^30 量级，
// 故 dq_q14 = (prod * dt_ms) / (1000 * 2 * 65536) = (prod * dt_ms) / gyroIntegralDen。
//
// 展开推导：q 存的是 Q14（2^14），ω 存的是 rad/s*2^16，因此乘积 prod 的尺度是
// 2^14 × 2^16 = 2^30（与“Q30”的数值量级一致）；要得到同样 Q14 尺度的增量，
// 需除以 2^16 把 2^30 拉回 2^14。再考虑系数 1/2 和 dt 由毫秒转秒（/1000）：
//
//	dq = prod × dt_ms / (2 × 1000 × 2^16) = prod × dt_ms / 131,072,000
const gyroIntegralDen = 131072000

// beta 为梯度下降修正增益（相当于 Madgwick 的 β）。越大则加速度修正越强、响应越快，但噪声更敏感。
// 典型值 0.1 左右；定点下用 QuatScale 的分数，此处约 0.1*16384 ≈ 1638。
const quatBeta = 1638

// InitQuaternion 将内部四元数设为单位四元数（无旋转）：q = (1, 0, 0, 0)。
// 使用前调用一次；若设备已水平静止，也可在 Calibrate 之后调用。
//
// 存储形式为 Q14：(QuatScale, 0, 0, 0)。quatTime 清零后，下一次 UpdateQuaternion
// 只记录时间、不积分，避免用未知的时间差更新。
func (d *Dev) InitQuaternion() {
	d.q0 = QuatScale
	d.q1 = 0
	d.q2 = 0
	d.q3 = 0
	d.quatTime = time.Time{}
}

// UpdateQuaternion 执行一步四元数融合：先按陀螺积分预测，再用加速度计做倾斜修正并归一化。
// 应周期性调用（建议 10–50 ms 间隔）。内部会读取校准后的陀螺与原始加速度。
//
// 调用周期与 dt：dt 取自 time.Now 的毫秒差，并限幅 200ms。若调用间隔过大
// （例如被阻塞），陀螺积分误差会明显变大，且加速度修正的线性化假设变差；
// 因此应尽量以固定周期调用。首次调用（或 InitQuaternion 后）只记录时间。
//
// 与 DMP 的关系：DMP 由芯片内部硬件完成同样的“陀螺积分 + 加速度修正”，
// 本实现用整数在 MCU 上复现其数据通路，输出格式与 DMP 一致，便于互换。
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
	wx := int32((int64(gx) * int64(gyroToRadSNum)) / int64(gyroToRadSDen))
	wy := int32((int64(gy) * int64(gyroToRadSNum)) / int64(gyroToRadSDen))
	wz := int32((int64(gz) * int64(gyroToRadSNum)) / int64(gyroToRadSDen))

	// ----- 3. 陀螺预测：dq = 0.5 * (q ⊗ ω) * dt，q_pred = q + dq -----
	// 四元数乘法 (q⊗ω)：ω = [0,wx,wy,wz]；q 为 Q14（2^14），ω 为 rad/s*2^16，
	// 故乘积尺度为 2^14 × 2^16 = 2^30 量级
	q0, q1, q2, q3 := d.q0, d.q1, d.q2, d.q3
	prod0 := int64(-q1)*int64(wx) + int64(-q2)*int64(wy) + int64(-q3)*int64(wz)
	prod1 := int64(q0)*int64(wx) + int64(q2)*int64(wz) + int64(-q3)*int64(wy)
	prod2 := int64(q0)*int64(wy) + int64(-q1)*int64(wz) + int64(q3)*int64(wx)
	prod3 := int64(q0)*int64(wz) + int64(q1)*int64(wy) + int64(-q2)*int64(wx)
	// dq_q14 = (prod * 0.5 * dt_sec) / 65536；即 (prod * dt_ms) / (1000*2*65536) = (prod * dt_ms) / gyroIntegralDen
	dq0 := int32((prod0 * int64(dtMs)) / gyroIntegralDen)
	dq1 := int32((prod1 * int64(dtMs)) / gyroIntegralDen)
	dq2 := int32((prod2 * int64(dtMs)) / gyroIntegralDen)
	dq3 := int32((prod3 * int64(dtMs)) / gyroIntegralDen)
	q0 += dq0
	q1 += dq1
	q2 += dq2
	q3 += dq3

	// ----- 4. 加速度修正：预测重力 f，与实测 a 做梯度下降 -----
	// 预测重力 f = 旋转(0,0,1)：q 为 Q14，f 由 q 的二次项构成，故为 Q28 量级
	// （最大约 2×2^28，仍在 int32 内）
	fx := 2 * (q1*q3 - q0*q2)
	fy := 2 * (q0*q1 + q2*q3)
	fz := q0*q0 - q1*q1 - q2*q2 + q3*q3
	// 实测加速度（缩小到与 f 同量级）：a 约 ±1e6，右移使约 ±QuatScale
	axs := int32(ax >> 6)
	ays := int32(ay >> 6)
	azs := int32(az >> 6)
	// 误差向量（叉积）∇ = a × f，用于梯度下降
	ex := ays*fz - azs*fy
	ey := azs*fx - axs*fz
	ez := axs*fy - ays*fx
	// 梯度步：修正量 ≈ beta * ∇。∇ 的方向就是“把预测重力转向实测重力”所需的
	// 旋转轴，把它加到四元数的向量部分（q1..q3，即旋转轴分量），即可让姿态向
	// 实测重力对齐；标量部分 q0 不直接修正，由下一步归一化自动满足约束。
	// 叉积本身是“加速度×预测重力”的量级乘积，右移 20 位是定点缩放（经验值），
	// 把乘 beta 后的修正量缩回到与四元数分量相近的范围，避免修正过猛引起振荡。
	q1 += (quatBeta * ex) >> 20
	q2 += (quatBeta * ey) >> 20
	q3 += (quatBeta * ez) >> 20

	// ----- 5. 归一化：q := q / |q|，保持 Q14 尺度 -----
	normSq := int64(q0)*int64(q0) + int64(q1)*int64(q1) + int64(q2)*int64(q2) + int64(q3)*int64(q3)
	if normSq == 0 {
		d.q0, d.q1, d.q2, d.q3 = QuatScale, 0, 0, 0
		return
	}
	// 牛顿法求 sqrt(normSq)：x_{n+1} = (x_n + normSq/x_n)/2；初值取 1<<(比特半长) 近似。
	// 初值循环每右移 2 位（除以 4）就把 x 左移 1 位，得到的 x 与真实平方根相差
	// 不超过 2 倍；牛顿迭代每次有效位数翻倍，10 次对 int64 已远远足够收敛。
	// 全程整数，避免浮点 sqrt。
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
	// q_norm = q * (QuatScale / x)，定点：scale = (QuatScale << 16) / x，再 (q * scale) >> 16。
	// 即先把 1/x 用 Q16 表示，再与 Q14 的 q 相乘并右移，使结果仍为模长 ≈ QuatScale
	// 的 Q14 四元数。
	scale := (int64(QuatScale) << 16) / x
	d.q0 = int32((int64(q0) * scale) >> 16)
	d.q1 = int32((int64(q1) * scale) >> 16)
	d.q2 = int32((int64(q2) * scale) >> 16)
	d.q3 = int32((int64(q3) * scale) >> 16)
	// 防止溢出：若超出 int16 范围则裁剪（与 GetQuaternionInt16 一致）
	const maxQ = int32(QuatScale)
	const minQ = -int32(QuatScale)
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

// GetQuaternionInt16 返回当前四元数，格式与 DMP 一致：int16，Q30（真实值 = 返回值/QuatScale）。
// 可与 mpu6050dmp.YawCentiDegFromQuat 或本包的 YawCentiDegFromQuat 配合使用。
//
// 内部 q 为 Q14 的 int32，取值已被裁剪到 ±QuatScale（±16384），因此转 int16
// 不会丢失有效位；int16 的剩余范围（到 ±32767）对应 DMP 允许的 |q|≤2.0。
func (d *Dev) GetQuaternionInt16() (w, x, y, z int16) {
	return int16(d.q0), int16(d.q1), int16(d.q2), int16(d.q3)
}

// YawCentiDegFromQuat 由 int16 四元数（Q30）计算偏航角 yaw，单位 0.01°（-18000~18000 表示 -180°~180°）。
// 公式（与 DMP 一致）：yaw = atan2(2*(qx*qy - qw*qz), 2*(qw^2 + qx^2) - 1)。
// 纯 int32 运算，无浮点。
//
// 定点细节：q 为 Q14，故 qw²+qx² 为 Q28；公式中的常数 1 需写成 Q28 的
// QuatScale*QuatScale（16384² = 2^28），分子的 2 倍不改变定点尺度。
// 分母为 0 时角度无定义，按 num 的符号饱和到 ±90°（返回 ±9000）。
// 结果的象限折叠与 arctan 近似见 atan2CentiDeg。
func YawCentiDegFromQuat(w, x, y, z int16) int32 {
	qw := int32(w)
	qx := int32(x)
	qy := int32(y)
	qz := int32(z)
	num := 2 * (qx*qy - qw*qz)
	den := 2*(qw*qw+qx*qx) - int32(QuatScale)*int32(QuatScale)
	if den == 0 {
		if num >= 0 {
			return 9000
		}
		return -9000
	}
	return atan2CentiDeg(num, den)
}

// atan2CentiDeg 整数近似 atan2(y, x)，返回值单位 0.01°，范围约 (-18000, 18000]。
//
// 算法（无浮点、无查表）：
//  1. 取 |x|、|y| 并记录符号；把较小的数放到 u、较大的放到 v（必要时交换，
//     并用 quadrant 标记），于是只需求 0..45° 范围内的角度。
//  2. base = 4500*u/v：在 0..45° 内用直线近似 atan，4500 即 45° 的 0.01° 值。
//     atan 在该区间近似线性，最大误差约 4°（出现在 26.6° 附近），用于航向显示
//     和低速 PID 足够；如需更高精度可换成多项式或查表。
//  3. 若发生过交换（原 |y|>|x|），角度 = 90° - base，即 base = 9000-base。
//  4. 根据 x、y 的原始符号把角度折叠回四个象限：
//     x<0,y>=0 -> 180°-base；x<0,y<0 -> 180°+base；x>=0,y<0 -> 360°-base；
//     最后把 >180° 的结果减 360°，使输出落在 (-180°, 180°]。
//
// base 用 uint32 计算防止乘积溢出，并在理论上限处截断到 4500。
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
