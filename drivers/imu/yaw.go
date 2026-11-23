package imu

/*
================================================================================
偏航积分器（纯逻辑）
================================================================================
输入：陀螺角速度（µ°/s）、距上次更新的毫秒数 dt、符号 sign（±1）。
处理：
  1. dt ≤ 0：忽略；dt > MaxDtMs：截断（防止长时间未调用导致巨大跳变）；
  2. |gyro| < Deadzone：视为 0（过滤静止温漂/震动）；
  3. 累加器 += gyro × sign × dt / 1000
     单位：(m°/s) × ms；换算：centideg = 累加器 / 10000。
--------------------------------------------------------------------------------
推导：gyro(µ°/s) × dt(ms) / 1e9 = 度；×100 = 0.01°；
     = gyro × dt / 1e7 centideg。
     gyro/1000 × dt = gyro×dt/1000；再 /10000 = gyro×dt/1e7。
示例：1°/s（1,000,000µ°/s）持续 1000ms → 100 centideg（1°）。
================================================================================
*/

// YawConfig 是积分器参数。
type YawConfig struct {
	DeadzoneMicro int32 // 陀螺死区，µ°/s；0 关闭
	MaxDtMs       int64 // 单次积分最大时间，ms
	Sign          int32 // 方向修正，+1 或 -1
}

// YawIntegrator 是纯整数偏航积分器。
type YawIntegrator struct {
	cfg         YawConfig
	accumulator int64 // 单位 (m°/s)×ms
}

// NewYawIntegrator 创建积分器；MaxDtMs 默认 2000ms，Sign 默认 +1。
func NewYawIntegrator(cfg YawConfig) *YawIntegrator {
	if cfg.MaxDtMs <= 0 {
		cfg.MaxDtMs = 2000
	}
	if cfg.Sign == 0 {
		cfg.Sign = 1
	}
	return &YawIntegrator{cfg: cfg}
}

// SetSign 修改偏航方向（±1）。
func (y *YawIntegrator) SetSign(sign int32) {
	if sign >= 0 {
		y.cfg.Sign = 1
	} else {
		y.cfg.Sign = -1
	}
}

// Update 输入陀螺角速度（µ°/s）与 dt（ms），返回更新后的 0.01°。
func (y *YawIntegrator) Update(gyroMicro int32, dtMs int64) int32 {
	if dtMs <= 0 {
		return y.YawCentiDeg()
	}
	if dtMs > y.cfg.MaxDtMs {
		dtMs = y.cfg.MaxDtMs
	}
	rot := gyroMicro
	if y.cfg.DeadzoneMicro > 0 {
		if rot > -y.cfg.DeadzoneMicro && rot < y.cfg.DeadzoneMicro {
			rot = 0
		}
	}
	y.accumulator += int64(rot) * int64(y.cfg.Sign) * dtMs / 1000
	return y.YawCentiDeg()
}

// YawCentiDeg 返回当前偏航（0.01°）。
func (y *YawIntegrator) YawCentiDeg() int32 {
	return int32(y.accumulator / 10000)
}

// Reset 清零偏航。
func (y *YawIntegrator) Reset() {
	y.accumulator = 0
}
