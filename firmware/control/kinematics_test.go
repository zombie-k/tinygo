package control

import "testing"

func TestAckermannMixGeometricLowerBound(t *testing.T) {
	// 满右舵（+100）：外轮 100%，内轮按 k=0.45 保持 55%（绝不拖胎为 0%）
	l, r := AckermannMix(100, 100)
	if l != 100 || r != 55 {
		t.Fatalf("AckermannMix(100, 100) = (%d, %d), want (100, 55)", l, r)
	}
	// 满左舵（-100）：左轮内侧 55%，右轮 100%
	l, r = AckermannMix(100, -100)
	if l != 55 || r != 100 {
		t.Fatalf("AckermannMix(100, -100) = (%d, %d), want (55, 100)", l, r)
	}
	// 半舵（+50）：内轮 = 100 * (10000 - 2250)/10000 = 77%
	l, r = AckermannMix(100, 50)
	if l != 100 || r != 77 {
		t.Fatalf("AckermannMix(100, 50) = (%d, %d), want (100, 77)", l, r)
	}
	// 倒车满右舵：外轮 -80%，内轮 -44%
	l, r = AckermannMix(-80, 100)
	if l != -80 || r != -44 {
		t.Fatalf("AckermannMix(-80, 100) = (%d, %d), want (-80, -44)", l, r)
	}
}

func TestArcadeMixProportionalScaling(t *testing.T) {
	l, r := ArcadeMix(50, 100)
	if l != 100 || r != -33 {
		t.Fatalf("ArcadeMix(50, 100) = (%d, %d), want (100, -33)", l, r)
	}
	l, r = ArcadeMix(0, -45)
	if l != -45 || r != 45 {
		t.Fatalf("ArcadeMix(0, -45) = (%d, %d), want (-45, 45)", l, r)
	}
}

func TestMixSteerCapsGate(t *testing.T) {
	// 无 CAP_STEER_SERVO 时强制退化差速且前轮回中
	l, r, s := mixSteer(STEER_ACKERMANN, 0, 60, 40)
	if l != 100 || r != 20 || s != 0 {
		t.Fatalf("without CAP_STEER_SERVO got (%d,%d,%d), want (100,20,0)", l, r, s)
	}
	// 有 CAP_STEER_SERVO 且阿克曼策略时前轮打角
	l, r, s = mixSteer(STEER_ACKERMANN, CAP_STEER_SERVO, 100, 100)
	if l != 100 || r != 55 || s != 100 {
		t.Fatalf("with CAP_STEER_SERVO got (%d,%d,%d), want (100,55,100)", l, r, s)
	}
}
