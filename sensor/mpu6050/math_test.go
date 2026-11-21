package mpu6050

import "testing"

func TestApplyDeadzone(t *testing.T) {
	if applyDeadzone(100, 200) != 0 {
		t.Fatal("inside")
	}
	if applyDeadzone(300, 200) != 300 {
		t.Fatal("outside")
	}
	if applyDeadzone(-50, 0) != -50 {
		t.Fatal("disabled")
	}
}

func TestSelectAxis(t *testing.T) {
	if selectAxis(YawAxisX, 1, 2, 3) != 1 {
		t.Fatal("X")
	}
	if selectAxis(YawAxisY, 1, 2, 3) != 2 {
		t.Fatal("Y")
	}
	if selectAxis(YawAxisZ, 1, 2, 3) != 3 {
		t.Fatal("Z")
	}
}

func TestIntegrateYaw(t *testing.T) {
	// 1 °/s = 1e6 µ°/s，持续 1000ms → +1° = 1e6 µ°
	const oneDegPerSec int32 = 1_000_000
	d := integrateYawµdeg(oneDegPerSec, 1, 1000)
	if d != 1_000_000 {
		t.Fatalf("got %d want 1e6", d)
	}
	if µdegToDegrees(d) != 1 {
		t.Fatal("degrees")
	}
	if µdegToCentiDeg(d) != 100 {
		t.Fatal("centi")
	}
	// 反向
	if integrateYawµdeg(oneDegPerSec, -1, 1000) != -1_000_000 {
		t.Fatal("sign")
	}
	// 90°：1°/s × 90s
	acc := int32(0)
	for i := 0; i < 90; i++ {
		acc += integrateYawµdeg(oneDegPerSec, 1, 1000)
	}
	if µdegToDegrees(acc) != 90 {
		t.Fatalf("90deg got %d", µdegToDegrees(acc))
	}
	if µdegToCentiDeg(acc) != 9000 {
		t.Fatalf("centi 90 got %d", µdegToCentiDeg(acc))
	}
}
