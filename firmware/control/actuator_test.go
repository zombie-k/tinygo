// 本文件覆盖执行器数学：
// Clamp100 限幅、Arcade/Ackermann 混控与正交 mixSteer、TurnPulseNs 分段线性与端点夹紧。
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

// 验证脉宽端点被钉死在 Min/Max，中位为 Mid+Trim，转向 0 取中位。
func TestTurnPulseNs(t *testing.T) {
	cfg := ServoConfig{MinPulseNs: 1_166_666, MidPulseNs: 1_500_000, MaxPulseNs: 1_833_333, TrimNs: 50_000}
	if got := TurnPulseNs(-100, cfg); got != 1_166_666 {
		t.Fatalf("min %d", got)
	}
	if got := TurnPulseNs(100, cfg); got != 1_833_333 {
		t.Fatalf("max %d", got)
	}
	if got := TurnPulseNs(0, cfg); got != 1_550_000 {
		t.Fatalf("center %d", got)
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
