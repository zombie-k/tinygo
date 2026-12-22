// 二维云台执行器状态机（纯 Go，可在主机 go test，零堆分配）。
package control

// 职责边界：
//   - 视觉侧（vision/follow）负责计算目标角；
//   - 本文件运行在 STM32 10ms 主循环（control.UpdateWithCaps）中，作为“安全执行器”负责四件事：
//     1. 机械软限位：把逻辑目标角夹紧在 Pitch/Yaw 对应的 ServoConfig 逻辑软限位内；
//     2. 10ms 斜坡平滑（Slew Rate）：每拍最多推进 SlewDegPerTick（整数度，零累计舍入漂移）；
//     3. 机械中位微调（TrimUs）与倒装映射：Step 输出端通过 AnglePulseUs 统一换算为 µs；
//     4. 手动模式（MODE_RC）PS2 十字键 10ms 分频手控，由控制层统一受 SELECT 急停最高优先级压制。

// GimbalConfig 是固件侧二维云台的机械限位、中位微调与平滑速率配置。
type GimbalConfig struct {
	Pitch           ServoConfig // 俯仰轴 µs 标定（逻辑软限位、回中位、TrimUs 微调、反装）
	Yaw             ServoConfig // 水平轴 µs 标定（逻辑软限位、回中位、TrimUs 微调、反装）
	SlewDegPerTick  int16       // 每 10ms 拍最大变化度数（Follow 默认 2° => 200°/s；<=0 表示不限速直达）
	ManualStepTicks uint8       // 手柄按住十字键时每隔多少个 10ms 拍步进 1°（0 时默认 2 => 50°/s）
}

func servoLogicalBoundsDeg(s ServoConfig) (minDeg, maxDeg int16) {
	n := s.normalized()
	return PulseUsToAngle(n.MinPulseUs), PulseUsToAngle(n.MaxPulseUs)
}

func servoCenterDeg(s ServoConfig) int16 {
	n := s.normalized()
	minDeg, maxDeg := PulseUsToAngle(n.MinPulseUs), PulseUsToAngle(n.MaxPulseUs)
	return clampInt16(PulseUsToAngle(n.MidPulseUs), minDeg, maxDeg)
}

// GimbalState 保存俯仰与水平两轴的目标角与当前平滑输出角（均处于逻辑坐标系，未叠加 Trim）。
type GimbalState struct {
	TargetPitch int16 // 俯仰目标逻辑角（度，按 Pitch 软限位夹紧）
	CurPitch    int16 // 经 10ms 斜坡平滑后的当前俯仰逻辑角（度，同时作为遥测 PitchDeg 上报）
	TargetYaw   int16 // 水平偏航目标逻辑角（度，按 Yaw 软限位夹紧）
	CurYaw      int16 // 经 10ms 斜坡平滑后的当前水平逻辑角（度，同时作为遥测 YawDeg 上报）
	manualDiv   uint8 // MODE_RC 持续按住 PS2 十字键时的步进分频计数器（0..ManualStepTicks-1）
}

// NewGimbalState 按 cfg 创建初始居中的云台状态（未配置中心角时默认 90°, 90°）。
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

// SetTargetPitch 设置俯仰目标角并按机械限位夹紧。
func (g *GimbalState) SetTargetPitch(angle int16, cfg GimbalConfig) {
	lo, hi := servoLogicalBoundsDeg(cfg.Pitch)
	g.TargetPitch = clampInt16(angle, lo, hi)
}

// SetTargetYaw 设置水平目标角并按机械限位夹紧。
func (g *GimbalState) SetTargetYaw(angle int16, cfg GimbalConfig) {
	lo, hi := servoLogicalBoundsDeg(cfg.Yaw)
	g.TargetYaw = clampInt16(angle, lo, hi)
}

// Center 将俯仰与水平目标角设为配置的居中角（当前角在后续 10ms 拍中经 Step 平滑回中）。
func (g *GimbalState) Center(cfg GimbalConfig) {
	g.TargetPitch = servoCenterDeg(cfg.Pitch)
	g.TargetYaw = servoCenterDeg(cfg.Yaw)
}

// UpdateManual 在 MODE_RC 下以 10ms 节拍响应 PS2 十字键与 Circle 回中键：
//   - 十字键 Up / Down  ：抬头（Pitch-） / 低头（Pitch+）
//   - 十字键 Left / Right：左转（Yaw-）   / 右转（Yaw+）
//   - Circle 边沿        ：双轴目标一键回中（实机无 L3/R3）
//
// 未按下任何云台相关键时不改写 Target，确保上位机云台控制帧不被覆盖。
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
	// 首拍按下立刻响应，持续按住时按 ManualStepTicks（×10ms）分频步进。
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

// Step 在每个 10ms 控制拍中推进当前逻辑角向目标角靠拢，并返回经 TrimUs、软限位与反装映射后的舵机硬件脉宽（µs）。
func (g *GimbalState) Step(cfg GimbalConfig) (pitchUs, yawUs uint16) {
	pLo, pHi := servoLogicalBoundsDeg(cfg.Pitch)
	yLo, yHi := servoLogicalBoundsDeg(cfg.Yaw)
	g.TargetPitch = clampInt16(g.TargetPitch, pLo, pHi)
	g.TargetYaw = clampInt16(g.TargetYaw, yLo, yHi)

	g.CurPitch = stepTowardInt16(g.CurPitch, g.TargetPitch, cfg.SlewDegPerTick)
	g.CurYaw = stepTowardInt16(g.CurYaw, g.TargetYaw, cfg.SlewDegPerTick)

	pitchUs = AnglePulseUs(g.CurPitch, cfg.Pitch)
	yawUs = AnglePulseUs(g.CurYaw, cfg.Yaw)
	return pitchUs, yawUs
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
