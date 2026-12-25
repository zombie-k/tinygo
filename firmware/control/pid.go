// 位置式整数 PID（纯 32 位运算，供五路循迹使用）。
package control

// PID 是带积分抗饱和与变步长缩放的位置式整数 PID（增益与输出均 ×1000）。
type PID struct {
	Kp, Ki, Kd  int32
	integral    int32
	maxIntegral int32
	prevError   int32
	hasPrev     bool
}

// NewPID 构造整数 PID 控制器。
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

// SetPID 更新增益并复位积分与微分历史。
func SetPID(p *PID, kp, ki, kd int32) {
	p.Kp = kp
	p.Ki = ki
	p.Kd = kd
	p.Reset()
}

// Reset 清空积分与上一拍误差，保留增益。
func (p *PID) Reset() {
	p.integral = 0
	p.prevError = 0
	p.hasPrev = false
}

// ClearDerivative 仅清除上一拍误差基线，用于丢线/回线阶跃时抑制微分冲击。
func (p *PID) ClearDerivative() {
	p.prevError = 0
	p.hasPrev = false
}

// ComputeError 以标称 10ms 步长执行一步 PID。
func (p *PID) ComputeError(err int32) int32 {
	return p.ComputeErrorDt(err, 10)
}

// ComputeErrorDt 按实测步长 dtMs（夹紧 [5, 100] ms）执行一步 PID。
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
