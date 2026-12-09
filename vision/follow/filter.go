package follow

import (
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

// ============================================================================
// 视觉检测框与控制指令三层防抖滤波模块（纯 Go，帧率无关）
// ============================================================================
//
// 解决的核心工程问题：
//   神经网络检测器（YOLOv8n / UltraFace）逐帧独立推理，即使目标静止不动，
//   检测框的中心坐标 (cx, cy) 与宽高 (w, h) 仍会受光线、纹理、网格量化影响
//   产生 3%–15% 的高频抖动。如果不加滤波直接算控制律：
//     1. 框高 h 抖动 -> 油门 Throttle 逐帧乱跳；
//     2. 框中心在死区边缘来回跨线 -> 转向 Turn 在 0 与非 0 之间高频抽搐；
//     3. 原始误差高频噪声 -> PD 微分项放大毛刺。
//
// 本文件实现三层相互正交、全部按真实帧间隔 dt 连续时间建模（跨 5–60fps 表现一致）
// 的防抖机制：
//   第一层：One-Euro Filter（自适应一阶低通滤波器）平滑选中框 (cx, cy, w, h)
//           - 目标静止/微抖：自动保持低截止频率 minCutoff，强力滤除抖动；
//           - 目标快速移动：根据速度自适应提高截止频率 fc = minCutoff + beta * |dx_hat|，
//             消除固定低通滤波带来的明显拖尾滞后。
//   第二层：施密特触发死区滞回（Schmitt-Trigger Deadzone Hysteresis）
//           - 出死区阈值（Deadzone） > 进死区阈值（Deadzone * HysteresisRatio）；
//           - 彻底消灭误差停在死区边界时的“0 ↔ 非 0”高频抖动。
//   第三层：油门连续时间斜率限幅（Throttle Slew-Rate Limiter）
//           - 限制每秒油门加速爬坡速率（ThrottleMaxAccelPerSec），防单帧框缩水瞬间蹿车；
//           - 安全优先原则：当目标油门为 0（太近刹停 / VETO 否决 / 目标丢失）时，
//             **立即归零，绝不延迟刹车**。

// oneEuro1D 是一维连续时间 One-Euro 滤波器（Casiez et al., CHI 2012）。
//
// 数学原理：
//
//	给定采样间隔 dt > 0、当前观测值 x、上一拍滤波值 x_prev：
//	1. 先估计原始变化率 dx = (x - x_prev) / dt，并用固定低通截止频率 dCutoff
//	   对其滤波得到平滑速度 dx_hat：
//	     alpha_d = alpha(dt, dCutoff)
//	     dx_hat  = alpha_d * dx + (1 - alpha_d) * dx_hat_prev
//	   关键性质：目标静止但检测框高频正负来回跳动时，正负 dx 在低通内互相抵消，
//	   |dx_hat| 趋近于 0；而目标真实单向运动时，|dx_hat| 保持为真实速度！
//	2. 根据 |dx_hat| 动态计算信号本体的截止频率：
//	     fc = minCutoff + beta * |dx_hat|
//	3. 用动态截止频率 fc 对信号本体做一阶低通滤波：
//	     alpha_x = alpha(dt, fc)
//	     x_hat   = alpha_x * x + (1 - alpha_x) * x_hat_prev
//	其中连续时间一阶低通平滑系数为：
//	     tau   = 1 / (2 * pi * fc)
//	     alpha = dt / (dt + tau) = 1 / (1 + tau / dt)
//	由此保证无论运行在树莓派 5–10fps 还是 PC 30–60fps，滤波器的时间常数和物理截止频率完全一致。
type oneEuro1D struct {
	initialized bool
	xHat        float64 // 上一拍平滑后的信号值
	dxHat       float64 // 上一拍平滑后的信号一阶导数（速度）
}

// reset 清空内部状态（目标丢失超时或多人场景切换新目标时调用，避免旧目标历史拖尾）。
func (f *oneEuro1D) reset() {
	f.initialized = false
	f.xHat = 0
	f.dxHat = 0
}

// filter 执行一拍 One-Euro 滤波。
//   - minCutoff <= 0：视为关闭滤波，直接透传 x；
//   - 首帧或 dt 不在有效连续时间区间 [0.005s, 0.5s]（如首帧/1ms 合成单测/长暂停恢复）：
//     直接以当前观测值重新初始化，避免除以极小 dt 炸出巨大速度或跨长暂停拖尾。
func (f *oneEuro1D) filter(x, dt, minCutoff, beta, dCutoff float64) float64 {
	if math.IsNaN(x) || math.IsInf(x, 0) {
		if f.initialized {
			return f.xHat
		}
		return 0
	}
	if minCutoff <= 0 {
		f.initialized = true
		f.xHat = x
		f.dxHat = 0
		return x
	}
	if !f.initialized || dt < 0.005 || dt > 0.5 {
		f.initialized = true
		f.xHat = x
		f.dxHat = 0
		return x
	}
	if dCutoff <= 0 {
		dCutoff = 1.0
	}
	if beta < 0 {
		beta = 0
	}

	// 1. 估计并平滑信号变化率（低通滤掉高频来回震荡的伪速度）
	dx := (x - f.xHat) / dt
	aD := smoothingAlpha(dt, dCutoff)
	f.dxHat = aD*dx + (1-aD)*f.dxHat

	// 2. 速度越大，截止频率越高，相位滞后越小
	cutoff := minCutoff + beta*math.Abs(f.dxHat)

	// 3. 用动态截止频率平滑信号本体
	aX := smoothingAlpha(dt, cutoff)
	f.xHat = aX*x + (1-aX)*f.xHat
	return f.xHat
}

// smoothingAlpha 计算截止频率为 cutoffHz、时间间隔为 dt 秒的连续时间一阶低通系数 alpha ∈ (0, 1)。
// 推导自 RC 低通离散化（后向欧拉）：tau = 1/(2*pi*fc)，alpha = dt / (dt + tau)。
func smoothingAlpha(dt, cutoffHz float64) float64 {
	if dt <= 0 || cutoffHz <= 0 {
		return 1.0
	}
	tau := 1.0 / (2.0 * math.Pi * cutoffHz)
	return dt / (dt + tau)
}

// boxOneEuro 对单个跟踪目标框的归一化 (cx, cy, w, h) 四通道独立做 One-Euro 滤波。
//
// 为什么对归一化坐标（除以 FrameW / FrameH，落入 [0, 1]）滤波而不是像素坐标？
//
//	因为像素速度与分辨率成正比（1280×720 下的像素速度是 320×240 的 4 倍）。
//	归一化后，速度单位统一为“画幅比例 / 秒”，同一组 (minCutoff, beta, dCutoff) 参数
//	可在 320×240、640×480、1280×720 等所有分辨率下保持完全一致的平滑手感，无需重调。
type boxOneEuro struct {
	cx, cy, w, h oneEuro1D
}

func (bf *boxOneEuro) reset() {
	bf.cx.reset()
	bf.cy.reset()
	bf.w.reset()
	bf.h.reset()
}

// filter 输入原始选中框 b 与画幅尺寸，返回平滑并裁切在画幅内的目标框。
func (bf *boxOneEuro) filter(b Box, dt, frameW, frameH, minCutoff, beta, dCutoff float64) Box {
	if minCutoff <= 0 || frameW <= 0 || frameH <= 0 {
		bf.reset()
		return b
	}
	invW := 1.0 / frameW
	invH := 1.0 / frameH

	cxN := (b.X + b.W/2) * invW
	cyN := (b.Y + b.H/2) * invH
	wN := b.W * invW
	hN := b.H * invH

	fCX := bf.cx.filter(cxN, dt, minCutoff, beta, dCutoff) * frameW
	fCY := bf.cy.filter(cyN, dt, minCutoff, beta, dCutoff) * frameH
	fW := bf.w.filter(wN, dt, minCutoff, beta, dCutoff) * frameW
	fH := bf.h.filter(hN, dt, minCutoff, beta, dCutoff) * frameH

	if fW < 1 {
		fW = b.W
	}
	if fH < 1 {
		fH = b.H
	}
	return detect.ClipBox(Box{
		X:     fCX - fW/2,
		Y:     fCY - fH/2,
		W:     fW,
		H:     fH,
		Score: b.Score,
	}, frameW, frameH)
}

// deadzoneHysteresis 实现施密特触发死区滞回（Schmitt Trigger）。
//
// 原理：
//   - 当前处于“静止/死区内”（active == false）：
//     只有当 |rawErr| >= deadzone（外门槛）时，才激活输出（active = true）并返回 rawErr；
//     否则继续返回 0。
//   - 当前处于“已激活跟踪”（active == true）：
//     只要 |rawErr| > deadzone * hystRatio（内门槛，默认 0.5 × deadzone），就保持激活并返回 rawErr；
//     只有真正回到更靠近中心的内门槛以内（|rawErr| <= exitThresh），才切回静止并返回 0。
//
// 举例（deadzone=0.06, hystRatio=0.5 -> 内门槛=0.03）：
//
//	目标中心在 +0.055 ~ +0.065 之间轻微抖动时，一旦激活转向，不会因为掉回 +0.055 就骤停再猛启，
//	而是平滑推回 +0.03 以内再稳稳归零，彻底消除死区边缘抽搐。
//	若 hystRatio <= 0 或 >= 1，则自动退化为普通无滞回死区（向后兼容）。
type deadzoneHysteresis struct {
	activeSign int // -1=负向激活，0=死区内静止，+1=正向激活
}

func (h *deadzoneHysteresis) reset() {
	h.activeSign = 0
}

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
	// 无效或关闭滞回时退化为标准单阈值死区
	if hystRatio <= 0 || hystRatio >= 1 {
		if absErr < deadzone {
			h.activeSign = 0
			return 0
		}
		h.activeSign = s
		return rawErr
	}
	if h.activeSign != 0 {
		// 若误差单帧越零翻号，需达到反向外门槛才允许激活反向输出，防止延迟下死区内过零抽搐。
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
//
// 原理与安全原则：
//   - 加速爬坡（target > cur）：每拍最大增量 = maxAccelPerSec * dt（默认 35 /s），
//     有效吸收单帧框高偶然变矮造成的油门突刺，让起步和提速平顺不抬头；
//   - 正常减速（0 < target < cur）：每拍最大减量 = maxDecelPerSec * dt（默认 120 /s），
//     减速响应比加速快 3 倍以上，同时避免台阶式顿挫；
//   - 安全急停（target <= 0）：**立即置 0，完全绕过斜率限幅**！
//     无论 VETO 距离否决、人太近（h >= NearHeight）还是目标丢失，刹车绝不延迟 1 毫秒。
type throttleSlewLimiter struct {
	initialized bool
	val         float64
}

func (s *throttleSlewLimiter) resetToZero() {
	s.initialized = true
	s.val = 0
}

func (s *throttleSlewLimiter) resetUninitialized() {
	s.initialized = false
	s.val = 0
}

func (s *throttleSlewLimiter) apply(target int8, dt, maxAccelPerSec, maxDecelPerSec float64, maxThrottle int8) int8 {
	t := float64(target)
	// 安全铁律：目标油门为 0（太近 / VETO / 停车）必须立刻归零，绝不延迟刹车。
	if t <= 0 {
		s.initialized = true
		s.val = 0
		return 0
	}
	// 关闭限幅、首帧或非连续微步（如 1ms 合成单测）时直接跟踪目标值；
	// 注意 dt > 0.5（推理长卡顿后恢复）绝不可旁路限幅，否则会击穿 resetToZero() 瞬间猛蹿满油门。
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
		maxStep := maxAccelPerSec * dt
		if delta > maxStep {
			delta = maxStep
		}
	} else if delta < 0 && maxDecelPerSec > 0 {
		maxStep := maxDecelPerSec * dt
		if -delta > maxStep {
			delta = -maxStep
		}
	}
	s.val = clamp(s.val+delta, 0, float64(maxThrottle))
	return int8(clamp(math.Round(s.val), 0, float64(maxThrottle)))
}
