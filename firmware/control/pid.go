// 位置式整数 PID（循迹等共用）。
package control

// 本文件是带时间步长缩放的位置式整数 PID：u = Kp·e + Ki·Σ(e·dt/10) + Kd·(e-e_prev)·10/dt。
// 增益约定 ×1000，输出同样 ×1000，调用方除回 1000；积分项按绝对值限幅做抗饱和。

// PID 是带积分抗饱和的整数 PID 控制器。
// 增益按约定 ×1000：ComputeError 的输出也按同样比例缩放。
type PID struct {
	// Kp、Ki、Kd 是 PID 系数（×1000）。
	Kp, Ki, Kd int32

	integral    int32 // 误差累加和 Σe
	maxIntegral int32 // 积分项绝对值限幅
	prevError   int32 // 上一次 ComputeError 的误差
	hasPrev     bool  // 首拍/Reset 后为 false，避免首拍微分冲击
}

// NewPID 构造 PID 控制器。增益 ×1000；maxIntegral 是积分累加和的绝对值
// 上限（抗饱和）。
func NewPID(kp, ki, kd, maxIntegral int32) PID {
	if maxIntegral < 0 {
		maxIntegral = -maxIntegral
	}
	return PID{
		Kp:          kp,
		Ki:          ki,
		Kd:          kd,
		maxIntegral: maxIntegral,
	}
}

// SetPID 更新增益并清空积分与上次误差历史。
func SetPID(p *PID, kp, ki, kd int32) {
	p.Kp = kp
	p.Ki = ki
	p.Kd = kd
	p.Reset()
}

// Reset 清空积分和上次误差，不改变增益。模式切换/进入 Offboard 时调用。
func (p *PID) Reset() {
	p.integral = 0
	p.prevError = 0
	p.hasPrev = false
}

// ClearDerivative 仅清除上拍误差基线（保留积分），用于丢线跳变 ±300 时抑制微分尖峰。
func (p *PID) ClearDerivative() {
	p.prevError = 0
	p.hasPrev = false
}

// ComputeError 对已算好的误差执行一步 PID（调用方已完成 target-current，
// 正误差对应正修正）。返回值为 Kp·e + Ki·Σe + Kd·(e-e_prev)，整体 ×1000。
// 每步先把误差累加进积分，再夹到 ±maxIntegral，防止积分饱和。
func (p *PID) ComputeError(err int32) int32 {
	return p.ComputeErrorDt(err, 10)
}

// ComputeErrorDt 按实际时间步长 dtMs（标称 10ms）执行一步 PID，避免主循环偶发
// 超拍（例如 I2C 阻塞回退）导致积分/微分等效增益漂移。dtMs 夹紧在 [5, 100] ms。
func (p *PID) ComputeErrorDt(err, dtMs int32) int32 {
	if dtMs < 5 {
		dtMs = 5
	} else if dtMs > 100 {
		dtMs = 100
	}

	p.integral += err * dtMs / 10
	if p.integral > p.maxIntegral {
		p.integral = p.maxIntegral
	} else if p.integral < -p.maxIntegral {
		p.integral = -p.maxIntegral
	}

	var derivative int32
	if p.hasPrev {
		derivative = (err - p.prevError) * 10 / dtMs
	}
	p.prevError = err
	p.hasPrev = true

	return p.Kp*err + p.Ki*p.integral + p.Kd*derivative
}
