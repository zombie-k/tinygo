// 二维相机云台安全执行器状态机（纯 Go，零堆分配，软限位 + 10ms 斜坡平滑 + µs 换算）。
package control

// GimbalConfig 描述俯仰/水平两轴的 µs 软限位、中位、微调、反装与 10ms 平滑速率。
type GimbalConfig struct {
	Pitch           ServoConfig
	Yaw             ServoConfig
	SlewDegPerTick  int16 // 每 10ms 拍最大变化角度（<=0 表示直达）
	ManualStepTicks uint8 // RC 十字键连续按住时的分频拍数（0 默认 2 -> 50°/s）
}

func servoLogicalBoundsDeg(s ServoConfig) (minDeg, maxDeg int16) {
	n := s.Normalized()
	return PulseUsToAngle(n.MinPulseUs), PulseUsToAngle(n.MaxPulseUs)
}

func servoCenterDeg(s ServoConfig) int16 {
	n := s.Normalized()
	minDeg, maxDeg := PulseUsToAngle(n.MinPulseUs), PulseUsToAngle(n.MaxPulseUs)
	return clampInt16(PulseUsToAngle(n.MidPulseUs), minDeg, maxDeg)
}

// GimbalState 保存俯仰/水平两轴逻辑目标角与斜坡平滑当前角。
type GimbalState struct {
	TargetPitch int16
	CurPitch    int16
	TargetYaw   int16
	CurYaw      int16
	manualDiv   uint8
}

// NewGimbalState 按 cfg 构造初始居中的云台状态。
func NewGimbalState(cfg GimbalConfig) GimbalState {
	pc := servoCenterDeg(cfg.Pitch)
	yc := servoCenterDeg(cfg.Yaw)
	return GimbalState{
		TargetPitch: pc,
		CurPitch:    pc,
		TargetYaw:   yc,
		CurYaw:      yc,
	}
}

func (g *GimbalState) SetTargetPitch(angle int16, cfg GimbalConfig) {
	lo, hi := servoLogicalBoundsDeg(cfg.Pitch)
	g.TargetPitch = clampInt16(angle, lo, hi)
}

func (g *GimbalState) SetTargetYaw(angle int16, cfg GimbalConfig) {
	lo, hi := servoLogicalBoundsDeg(cfg.Yaw)
	g.TargetYaw = clampInt16(angle, lo, hi)
}

func (g *GimbalState) Center(cfg GimbalConfig) {
	g.TargetPitch = servoCenterDeg(cfg.Pitch)
	g.TargetYaw = servoCenterDeg(cfg.Yaw)
}

// UpdateManual 在 MODE_RC 下以 10ms 节拍响应 PS2 十字键微调与 Circle 一键回中。
func (g *GimbalState) UpdateManual(buttons, pressed uint16, cfg GimbalConfig) {
	if pressed&BTN_CIRCLE != 0 {
		g.Center(cfg)
		g.manualDiv = 0
		return
	}
	if buttons&BTN_DPAD_MASK == 0 {
		g.manualDiv = 0
		return
	}
	stepTicks := cfg.ManualStepTicks
	if stepTicks == 0 {
		stepTicks = 2
	}
	if pressed&BTN_DPAD_MASK == 0 {
		g.manualDiv++
		if g.manualDiv < stepTicks {
			return
		}
		g.manualDiv = 0
	} else {
		g.manualDiv = 0
	}

	if buttons&BTN_PAD_UP != 0 {
		g.SetTargetPitch(g.TargetPitch-1, cfg)
	} else if buttons&BTN_PAD_DOWN != 0 {
		g.SetTargetPitch(g.TargetPitch+1, cfg)
	}
	if buttons&BTN_PAD_LEFT != 0 {
		g.SetTargetYaw(g.TargetYaw-1, cfg)
	} else if buttons&BTN_PAD_RIGHT != 0 {
		g.SetTargetYaw(g.TargetYaw+1, cfg)
	}
}

// Step 每 10ms 推进平滑角并返回经 TrimUs/软限位/Invert 换算后的硬件脉宽（µs）。
func (g *GimbalState) Step(cfg GimbalConfig) (pitchUs, yawUs uint16) {
	pLo, pHi := servoLogicalBoundsDeg(cfg.Pitch)
	yLo, yHi := servoLogicalBoundsDeg(cfg.Yaw)
	g.TargetPitch = clampInt16(g.TargetPitch, pLo, pHi)
	g.TargetYaw = clampInt16(g.TargetYaw, yLo, yHi)

	g.CurPitch = stepTowardInt16(g.CurPitch, g.TargetPitch, cfg.SlewDegPerTick)
	g.CurYaw = stepTowardInt16(g.CurYaw, g.TargetYaw, cfg.SlewDegPerTick)

	return AnglePulseUs(g.CurPitch, cfg.Pitch), AnglePulseUs(g.CurYaw, cfg.Yaw)
}

func stepTowardInt16(cur, target, maxStep int16) int16 {
	if maxStep <= 0 {
		return target
	}
	diff := target - cur
	if diff > maxStep {
		return cur + maxStep
	}
	if diff < -maxStep {
		return cur - maxStep
	}
	return target
}

func clampInt16(v, lo, hi int16) int16 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}
