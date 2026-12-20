package main

import "github.com/zombie-k/tinygo/firmware/control"

// ============================================================================
// 二维云台执行器状态机（纯 Go，可在主机 go test）
// ============================================================================
//
// 职责边界：
//   - 视觉侧（vision/follow）负责计算目标角；
//   - 本文件运行在 STM32 10ms 主循环中，作为“安全执行器”负责四件事：
//     1. 机械软限位：把目标角夹紧在 [PitchMin, PitchMax] / [YawMin, YawMax]；
//     2. 10ms 斜坡平滑（Slew Rate）：每拍最多推进 SlewDegPerTick（Follow 默认 2° = 200°/s），
//        防止失联/急停回 90° 时舵机猛甩撞限位或扯断排线；
//     3. 机械中位微调（Trim）：写入 PCA9685 前叠加 PitchTrim / YawTrim 修正舵盘安装偏差；
//     4. 手动模式（MODE_RC）PS2 十字键手控 + Circle/R3 一键回中，方便脱离树莓派标定行程。

const (
	gimbalDPadMask   uint16 = control.BTN_PAD_UP | control.BTN_PAD_DOWN | control.BTN_PAD_LEFT | control.BTN_PAD_RIGHT
	gimbalCenterMask uint16 = control.BTN_CIRCLE | control.BTN_R3
)

// GimbalConfig 是固件侧二维云台的机械限位、中位微调与平滑速率配置。
type GimbalConfig struct {
	PitchMin        int   // 俯仰逻辑角机械软下限（0..180°，保护 CSI 排线不拉扯）
	PitchMax        int   // 俯仰逻辑角机械软上限（0..180°）
	PitchCenter     int   // 俯仰逻辑居中角（度，<=0 时默认 90°）
	PitchTrim       int   // 俯仰机械中位微调偏置（度），写入舵机前叠加并在软限位内夹紧
	PitchInvert     bool  // true 时输出到舵机的物理角为 180 - (CurPitch + PitchTrim)
	YawMin          int   // 水平偏航逻辑角机械软下限（0..180°）
	YawMax          int   // 水平偏航逻辑角机械软上限（0..180°）
	YawCenter       int   // 水平偏航逻辑居中角（度，<=0 时默认 90°）
	YawTrim         int   // 水平偏航机械中位微调偏置（度），修正舵盘安装偏差
	YawInvert       bool  // true 时输出到舵机的物理角为 180 - (CurYaw + YawTrim)，屏蔽倒装方向
	SlewDegPerTick  int   // 每 10ms 拍最大变化度数（Follow 默认 2° => 200°/s；<=0 表示不限速直达）
	ManualStepTicks uint8 // 手柄按住十字键时每隔多少拍（×10ms）步进 1°（Follow 默认 1 => 100°/s）
}

func (cfg GimbalConfig) pitchCenter() int {
	c := cfg.PitchCenter
	if c <= 0 {
		c = 90
	}
	if cfg.PitchMax > 0 {
		c = clampInt(c, cfg.PitchMin, cfg.PitchMax)
	}
	return c
}

func (cfg GimbalConfig) yawCenter() int {
	c := cfg.YawCenter
	if c <= 0 {
		c = 90
	}
	if cfg.YawMax > 0 {
		c = clampInt(c, cfg.YawMin, cfg.YawMax)
	}
	return c
}

// Gimbal 保存俯仰与水平两轴的目标角与当前平滑输出角（均处于逻辑坐标系，未叠加 Trim）。
type Gimbal struct {
	TargetPitch int   // 俯仰目标逻辑角（度，默认居中见 GimbalConfig.PitchCenter，按 [PitchMin, PitchMax] 夹紧）
	CurPitch    int   // 经 10ms 斜坡平滑后的当前俯仰逻辑角（度，同时作为遥测 PitchDeg 上报）
	TargetYaw   int   // 水平偏航目标逻辑角（度，默认居中见 GimbalConfig.YawCenter，按 [YawMin, YawMax] 夹紧）
	CurYaw      int   // 经 10ms 斜坡平滑后的当前水平逻辑角（度，同时作为遥测 YawDeg 上报）
	manualDiv   uint8 // MODE_RC 持续按住 PS2 十字键时的步进分频计数器（0..ManualStepTicks-1）
}

// NewGimbal 按 cfg 创建初始居中的云台状态（未配置中心角时默认 90°, 90°）。
func NewGimbal(cfg GimbalConfig) Gimbal {
	pc := cfg.pitchCenter()
	yc := cfg.yawCenter()
	return Gimbal{
		TargetPitch: pc,
		CurPitch:    pc,
		TargetYaw:   yc,
		CurYaw:      yc,
	}
}

// SetTargetPitch 设置俯仰目标角并按机械限位夹紧。
func (g *Gimbal) SetTargetPitch(angle int, cfg GimbalConfig) {
	g.TargetPitch = clampInt(angle, cfg.PitchMin, cfg.PitchMax)
}

// SetTargetYaw 设置水平目标角并按机械限位夹紧。
func (g *Gimbal) SetTargetYaw(angle int, cfg GimbalConfig) {
	g.TargetYaw = clampInt(angle, cfg.YawMin, cfg.YawMax)
}

// SyncPitch 将俯仰目标角与当前角同步到指定逻辑角（经软限位夹紧），
// 供 CMD_STEERING_PULSE 直测脉宽后同步状态，避免切回角度模式时无斜坡猛甩回旧角度。
func (g *Gimbal) SyncPitch(angle int, cfg GimbalConfig) {
	clamped := clampInt(angle, cfg.PitchMin, cfg.PitchMax)
	g.TargetPitch = clamped
	g.CurPitch = clamped
}

// Center 将俯仰与水平目标角设为配置的居中角（当前角会在后续 10ms 拍中经 Step 平滑回中，不猛甩）。
func (g *Gimbal) Center(cfg GimbalConfig) {
	g.TargetPitch = cfg.pitchCenter()
	g.TargetYaw = cfg.yawCenter()
}

// UpdateManual 在 MODE_RC 下响应 PS2 十字键与 Circle/R3 回中键：
//   - 十字键 Up / Down  ：抬头（Pitch-） / 低头（Pitch+）
//   - 十字键 Left / Right：左转（Yaw-）   / 右转（Yaw+）
//   - Circle 或 R3 边沿  ：双轴目标一键回中（cfg.PitchCenter / cfg.YawCenter）
//
// 未按下任何云台相关键时不改写 Target，确保未武装时上位机调参帧（PERM_TUNE）不被覆盖。
func (g *Gimbal) UpdateManual(buttons, pressed uint16, cfg GimbalConfig) {
	if pressed&gimbalCenterMask != 0 {
		g.Center(cfg)
		g.manualDiv = 0
		return
	}

	if buttons&gimbalDPadMask == 0 {
		g.manualDiv = 0
		return
	}

	stepTicks := cfg.ManualStepTicks
	if stepTicks == 0 {
		stepTicks = 2
	}
	// 首拍按下立刻响应，持续按住时按 ManualStepTicks 分频步进，手感跟手且易于微调。
	if pressed&gimbalDPadMask == 0 {
		g.manualDiv++
		if g.manualDiv < stepTicks {
			return
		}
		g.manualDiv = 0
	} else {
		g.manualDiv = 0
	}

	if buttons&control.BTN_PAD_UP != 0 {
		g.SetTargetPitch(g.TargetPitch-1, cfg)
	} else if buttons&control.BTN_PAD_DOWN != 0 {
		g.SetTargetPitch(g.TargetPitch+1, cfg)
	}
	if buttons&control.BTN_PAD_LEFT != 0 {
		g.SetTargetYaw(g.TargetYaw-1, cfg)
	} else if buttons&control.BTN_PAD_RIGHT != 0 {
		g.SetTargetYaw(g.TargetYaw+1, cfg)
	}
}

// Step 在每个 10ms 控制拍中推进当前角向目标角靠拢，并返回叠加 Trim、反装映射且夹在 [0, 180] 的舵机物理输出角。
func (g *Gimbal) Step(cfg GimbalConfig) (pitchOut, yawOut int) {
	g.TargetPitch = clampInt(g.TargetPitch, cfg.PitchMin, cfg.PitchMax)
	g.TargetYaw = clampInt(g.TargetYaw, cfg.YawMin, cfg.YawMax)

	g.CurPitch = stepTowardInt(g.CurPitch, g.TargetPitch, cfg.SlewDegPerTick)
	g.CurYaw = stepTowardInt(g.CurYaw, g.TargetYaw, cfg.SlewDegPerTick)

	pitchOut = mapServoAngle(g.CurPitch, cfg.PitchTrim, cfg.PitchMin, cfg.PitchMax, cfg.PitchInvert)
	yawOut = mapServoAngle(g.CurYaw, cfg.YawTrim, cfg.YawMin, cfg.YawMax, cfg.YawInvert)
	return pitchOut, yawOut
}

// mapServoAngle 先叠加机械中位微调 Trim 并在软限位 [lo, hi] 内夹紧，防止非零 Trim
// 把舵机顶出保护 CSI 排线的机械软限位，再按需要做倒装映射。
func mapServoAngle(logical, trim, lo, hi int, invert bool) int {
	a := clampInt(logical+trim, lo, hi)
	if invert {
		a = 180 - a
	}
	return clampInt(a, 0, 180)
}

func stepTowardInt(cur, target, maxStep int) int {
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

func clampInt(v, lo, hi int) int {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}
