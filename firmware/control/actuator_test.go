// 本文件覆盖执行器数学：
// Clamp100 限幅、Arcade/Ackermann 混控与正交 mixSteer、TurnPulseUs/PulseToSteerAngle 与 AnglePulseUs 往返校验。
// 测试名保持英文，断言值与生产常量一致。

package control

import "testing"

// 验证 Arcade 混控在任一侧超 100 时按最大绝对值等比缩放，而非截断单侧。
func TestArcadeMixNormalizes(t *testing.T) {
	l, r := ArcadeMix(100, 100)
	if l != 100 || r != 0 {
		t.Fatalf("got %d,%d", l, r)
	}
	l, r = ArcadeMix(50, 100)
	if l != 100 || r != -33 {
		t.Fatalf("got %d,%d", l, r)
	}
}

// 验证阿克曼混控：正转/反转内轮按比例减速，满舵时内轮为 0、外轮保持。
func TestAckermannMix(t *testing.T) {
	if l, r := AckermannMix(100, 50); l != 100 || r != 50 {
		t.Fatalf("got %d,%d", l, r)
	}
	if l, r := AckermannMix(-100, 50); l != -100 || r != -50 {
		t.Fatalf("got %d,%d", l, r)
	}
	if l, r := AckermannMix(100, -100); l != 0 || r != 100 {
		t.Fatalf("got %d,%d", l, r)
	}
}

// 验证转向脉宽端点被钉死在 Min/Max，中位为 Mid+Trim，Invert 前置取反且 PulseToSteerAngle 精确反算。
func TestTurnPulseUsAndSteerAngle(t *testing.T) {
	cfg := ServoConfig{MinPulseUs: 1167, MidPulseUs: 1500, MaxPulseUs: 1833, TrimUs: 50}
	if got := TurnPulseUs(-100, cfg); got != 1167 {
		t.Fatalf("min %d", got)
	}
	if got := TurnPulseUs(100, cfg); got != 1833 {
		t.Fatalf("max %d", got)
	}
	if got := TurnPulseUs(0, cfg); got != 1550 {
		t.Fatalf("center %d", got)
	}
	if got := PulseToSteerAngle(1167, cfg); got != 0 {
		t.Fatalf("left lock angle = %d, want 0", got)
	}
	if got := PulseToSteerAngle(1550, cfg); got != 90 {
		t.Fatalf("center angle = %d, want 90", got)
	}
	if got := PulseToSteerAngle(1833, cfg); got != 180 {
		t.Fatalf("right lock angle = %d, want 180", got)
	}

	// Invert=true 在插值前取反输入：不越出物理硬端点且中位保持 Mid+Trim
	invCfg := cfg
	invCfg.Invert = true
	if got := TurnPulseUs(-100, invCfg); got != 1833 {
		t.Fatalf("invert left = %d, want 1833", got)
	}
	if got := TurnPulseUs(100, invCfg); got != 1167 {
		t.Fatalf("invert right = %d, want 1167", got)
	}
	if got := TurnPulseUs(0, invCfg); got != 1550 {
		t.Fatalf("invert center = %d, want 1550", got)
	}
	if got := PulseToSteerAngle(1833, invCfg); got != 0 {
		t.Fatalf("invert left lock angle = %d, want 0", got)
	}
	if got := PulseToSteerAngle(1550, invCfg); got != 90 {
		t.Fatalf("invert center angle = %d, want 90", got)
	}
	if got := PulseToSteerAngle(1167, invCfg); got != 180 {
		t.Fatalf("invert right lock angle = %d, want 180", got)
	}

	// 零值 ServoConfig 安全退化为 [500, 2500]
	lo, hi := (ServoConfig{}).Bounds()
	if lo != 500 || hi != 2500 {
		t.Fatalf("zero Bounds = (%d,%d), want (500,2500)", lo, hi)
	}
}

// 验证 AngleToPulseUs/PulseUsToAngle 全量 0..180° 可逆性与 3000µs 镜像恒等式，
// 以及 AnglePulseUs 非对称软限位在 Invert 前夹紧的严格顺序。
func TestAnglePulseUsRoundTripAndInvertOrder(t *testing.T) {
	for deg := int16(0); deg <= 180; deg++ {
		us := AngleToPulseUs(deg)
		if got := PulseUsToAngle(us); got != deg {
			t.Fatalf("PulseUsToAngle(AngleToPulseUs(%d)) = %d", deg, got)
		}
		if sum := us + AngleToPulseUs(180-deg); sum != 3000 {
			t.Fatalf("mirror broken at %d°: %d + %d = %d", deg, us, AngleToPulseUs(180-deg), sum)
		}
	}
	// 非对称软限位 15°..175°（667..2444 µs）+ Invert=true：
	// 15° 先夹在 667 µs 再镜像 3000-667 = 2333 µs（165°）；175° 先夹在 2444 µs 再镜像 556 µs（5°）。
	cfg := ServoConfig{
		MinPulseUs: AngleToPulseUs(15),
		MidPulseUs: AngleToPulseUs(80),
		MaxPulseUs: AngleToPulseUs(175),
		TrimUs:     50,
		Invert:     true,
	}
	if got := AnglePulseUs(0, cfg); got != 3000-AngleToPulseUs(15) {
		t.Fatalf("asymmetric invert low clamp got %d, want %d", got, 3000-AngleToPulseUs(15))
	}
	if got := AnglePulseUs(180, cfg); got != 3000-AngleToPulseUs(175) {
		t.Fatalf("asymmetric invert high clamp got %d, want %d", got, 3000-AngleToPulseUs(175))
	}
	p90 := AnglePulseUs(90, cfg)
	if p90 != 3000-(1500+50) {
		t.Fatalf("AnglePulseUs(90) = %d, want 1450", p90)
	}
	if got := PulseToLogicalAngle(p90, cfg); got != 90 {
		t.Fatalf("PulseToLogicalAngle(%d) = %d, want 90", p90, got)
	}
}

// 验证 Clamp100 的双向夹紧与区间内直通。
func TestClamp100(t *testing.T) {
	if got := Clamp100(-101); got != -100 {
		t.Fatalf("low got %d", got)
	}
	if got := Clamp100(101); got != 100 {
		t.Fatalf("high got %d", got)
	}
	if got := Clamp100(42); got != 42 {
		t.Fatalf("pass-through got %d", got)
	}
}

// 验证 STEER_ARCADE(t=0, ±s) 天然等价原地反向旋转且前轮回中（Steering=0）；
// STEER_ACKERMANN 仅 CAP_STEER_SERVO 生效。
func TestMixSteerOrthogonal(t *testing.T) {
	if l, r, s := mixSteer(STEER_ARCADE, CAP_STEER_SERVO, 0, -50); l != -50 || r != 50 || s != 0 {
		t.Fatalf("arcade left-in-place got %d,%d steer=%d", l, r, s)
	}
	if l, r, s := mixSteer(STEER_ARCADE, CAP_STEER_SERVO, 0, 50); l != 50 || r != -50 || s != 0 {
		t.Fatalf("arcade right-in-place got %d,%d steer=%d", l, r, s)
	}
	if l, r, s := mixSteer(STEER_ACKERMANN, CAP_STEER_SERVO, 100, 50); l != 100 || r != 50 || s != 50 {
		t.Fatalf("ackermann got %d,%d steer=%d", l, r, s)
	}
	// 无 CAP_STEER_SERVO 时强制退化为差速且前轮回中
	if l, r, s := mixSteer(STEER_ACKERMANN, 0, 50, 50); l != 100 || r != 0 || s != 0 {
		t.Fatalf("no-servo fallback got %d,%d steer=%d", l, r, s)
	}
}

// 验证混控前输入先夹紧：输入 200 不得放大输出，反转同样按幅值夹紧。
func TestMixesSaturate(t *testing.T) {
	if l, r := ArcadeMix(200, 0); l != 100 || r != 100 {
		t.Fatalf("arcade input clamp got %d,%d", l, r)
	}
	if l, r := AckermannMix(-200, 50); l != -100 || r != -50 {
		t.Fatalf("ackermann input clamp got %d,%d", l, r)
	}
}
