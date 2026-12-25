package follow

import (
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

// derivFilter 是带一阶低通滤波的连续时间微分器（供云台与底盘 PD 共用）。
type derivFilter struct {
	prev    float64
	filt    float64
	hasPrev bool
}

func (d *derivFilter) reset() {
	d.hasPrev = false
	d.filt = 0
}

func (d *derivFilter) update(val, dt, tau float64, enabled bool) float64 {
	if d.hasPrev && enabled && dt >= 0.005 && dt <= 0.5 {
		rawDeriv := (val - d.prev) / dt
		alpha := dt / (tau + dt)
		d.filt = (1-alpha)*d.filt + alpha*rawDeriv
	} else {
		d.filt = 0
	}
	d.prev = val
	d.hasPrev = true
	return d.filt
}

// oneEuro1D 是一维连续时间 One-Euro 自适应低通滤波器。
type oneEuro1D struct {
	initialized bool
	xHat        float64
	dxHat       float64
}

func (f *oneEuro1D) reset() {
	f.initialized = false
	f.xHat = 0
	f.dxHat = 0
}

func (f *oneEuro1D) filter(x, dt, minCutoff, beta, dCutoff float64) float64 {
	if math.IsNaN(x) || math.IsInf(x, 0) {
		if f.initialized {
			return f.xHat
		}
		return 0
	}
	if minCutoff <= 0 {
		f.initialized, f.xHat, f.dxHat = true, x, 0
		return x
	}
	if !f.initialized || dt < 0.005 || dt > 0.5 {
		f.initialized, f.xHat, f.dxHat = true, x, 0
		return x
	}
	if dCutoff <= 0 {
		dCutoff = 1.0
	}
	if beta < 0 {
		beta = 0
	}
	dx := (x - f.xHat) / dt
	aD := smoothingAlpha(dt, dCutoff)
	f.dxHat = aD*dx + (1-aD)*f.dxHat
	cutoff := minCutoff + beta*math.Abs(f.dxHat)
	aX := smoothingAlpha(dt, cutoff)
	f.xHat = aX*x + (1-aX)*f.xHat
	return f.xHat
}

func smoothingAlpha(dt, cutoffHz float64) float64 {
	if dt <= 0 || cutoffHz <= 0 {
		return 1.0
	}
	tau := 1.0 / (2.0 * math.Pi * cutoffHz)
	return dt / (dt + tau)
}

// boxOneEuro 对归一化 (cx, cy, w, h) 执行分辨率无关的 One-Euro 平滑。
type boxOneEuro struct {
	cx, cy, w, h oneEuro1D
}

func (bf *boxOneEuro) reset() {
	bf.cx.reset()
	bf.cy.reset()
	bf.w.reset()
	bf.h.reset()
}

func (bf *boxOneEuro) filter(b Box, dt, frameW, frameH, minCutoff, beta, dCutoff float64) Box {
	if minCutoff <= 0 || frameW <= 0 || frameH <= 0 {
		bf.reset()
		return b
	}
	invW, invH := 1.0/frameW, 1.0/frameH
	fCX := bf.cx.filter((b.X+b.W/2)*invW, dt, minCutoff, beta, dCutoff) * frameW
	fCY := bf.cy.filter((b.Y+b.H/2)*invH, dt, minCutoff, beta, dCutoff) * frameH
	fW := bf.w.filter(b.W*invW, dt, minCutoff, beta, dCutoff) * frameW
	fH := bf.h.filter(b.H*invH, dt, minCutoff, beta, dCutoff) * frameH
	if fW < 1 {
		fW = b.W
	}
	if fH < 1 {
		fH = b.H
	}
	return detect.ClipBox(Box{
		X: fCX - fW/2, Y: fCY - fH/2, W: fW, H: fH, Score: b.Score,
	}, frameW, frameH)
}

// deadzoneHysteresis 是单轴施密特触发死区滞回（每轴唯一实例，统一控制与 HUD 口径）。
type deadzoneHysteresis struct {
	activeSign int
}

func (h *deadzoneHysteresis) reset() { h.activeSign = 0 }

func signOf(v float64) int {
	if v > 0 {
		return 1
	}
	if v < 0 {
		return -1
	}
	return 0
}

func (h *deadzoneHysteresis) apply(rawErr, deadzone, hystRatio float64) float64 {
	s := signOf(rawErr)
	if deadzone <= 0 {
		h.activeSign = s
		return rawErr
	}
	absErr := math.Abs(rawErr)
	if hystRatio <= 0 || hystRatio >= 1 {
		if absErr < deadzone {
			h.activeSign = 0
			return 0
		}
		h.activeSign = s
		return rawErr
	}
	if h.activeSign != 0 {
		if s != h.activeSign {
			if absErr >= deadzone {
				h.activeSign = s
				return rawErr
			}
			h.activeSign = 0
			return 0
		}
		if absErr <= deadzone*hystRatio {
			h.activeSign = 0
			return 0
		}
		return rawErr
	}
	if absErr >= deadzone {
		h.activeSign = s
		return rawErr
	}
	return 0
}

// throttleSlewLimiter 是带“零值急停旁路”的连续时间油门斜率限幅器。
type throttleSlewLimiter struct {
	initialized bool
	val         float64
}

func (s *throttleSlewLimiter) resetToZero() {
	s.initialized = true
	s.val = 0
}

func (s *throttleSlewLimiter) apply(target int8, dt, maxAccelPerSec, maxDecelPerSec float64, maxThrottle int8) int8 {
	t := float64(target)
	if t <= 0 {
		s.initialized = true
		s.val = 0
		return 0
	}
	if (maxAccelPerSec <= 0 && maxDecelPerSec <= 0) || !s.initialized || (dt > 0 && dt < 0.005) {
		s.initialized = true
		s.val = t
		return target
	}
	if dt <= 0 {
		return int8(clamp(math.Round(s.val), 0, float64(maxThrottle)))
	}
	if dt > 0.5 {
		dt = 0.5
	}
	delta := t - s.val
	if delta > 0 && maxAccelPerSec > 0 {
		delta = min(delta, maxAccelPerSec*dt)
	} else if delta < 0 && maxDecelPerSec > 0 {
		delta = max(delta, -maxDecelPerSec*dt)
	}
	s.val = clamp(s.val+delta, 0, float64(maxThrottle))
	return int8(clamp(math.Round(s.val), 0, float64(maxThrottle)))
}
