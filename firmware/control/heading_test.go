package control

import "testing"

func TestHeadingHoldBothPolaritiesAndDamping(t *testing.T) {
	cfg := HeadingHoldConfig{
		Kp:               100,
		Ki:               20,
		Kd:               80,
		DeadbandCentiDeg: 100, // 1°
		MaxTurn:          25,
	}

	for _, sign := range []int32{1, -1} {
		var hs HeadingState
		// 首拍锁定目标角 0
		if got := UpdateHeadingHold(&hs, 0, 0, true, sign, &cfg, 50); got != 0 {
			t.Fatalf("sign=%d lock tick got %d, want 0", sign, got)
		}
		// 物理向左偏（CCW +5° = +500 cdeg；sign=-1 时原始读数为 -500）-> 应输出正 turn 向右纠偏
		rawLeftDrift := int32(500) * sign
		turnRight := UpdateHeadingHold(&hs, 20, rawLeftDrift, true, sign, &cfg, 50)
		if turnRight <= 0 {
			t.Fatalf("sign=%d CCW drift produced turn=%d, want >0 (CW correction)", sign, turnRight)
		}
		// 物理向右偏（CW -5° = -500 cdeg）-> 应输出负 turn 向左纠偏
		hs.Reset()
		UpdateHeadingHold(&hs, 0, 0, true, sign, &cfg, 50)
		rawRightDrift := int32(-500) * sign
		turnLeft := UpdateHeadingHold(&hs, 20, rawRightDrift, true, sign, &cfg, 50)
		if turnLeft >= 0 {
			t.Fatalf("sign=%d CW drift produced turn=%d, want <0 (CCW correction)", sign, turnLeft)
		}
	}
}

func TestResetAvoidPreservesHotTunedHeading(t *testing.T) {
	cfg := Config{
		DefaultMode: MODE_AUTO_AVOID,
		Caps:        CAP_AUTO_AVOID | CAP_IMU,
		Avoid: AvoidConfig{
			Heading: HeadingHoldConfig{Kp: 85, Ki: 15, Kd: 90, DeadbandCentiDeg: 150, MaxTurn: 15},
		},
	}
	st := NewState(&cfg)
	st.SetHeadingHold(220, 45, 80)

	ResetAvoid(&st.Avoid)
	if st.Heading.Kp != 220 || st.Heading.Ki != 45 || st.Heading.DeadbandCentiDeg != 80 || st.Heading.Kd != 90 {
		t.Fatalf("ResetAvoid clobbered hot-tuned State.Heading: %+v", st.Heading)
	}
}
