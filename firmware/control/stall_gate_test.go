package control

import "testing"

// TestStallRearmWithNonZeroTargetDoesNotRetrip 验证 P0-2 修复：
// 触发 FAILSAFE_STALL 后，操作员在非零摇杆输入下按 START（或 Offboard 同拍 SetReady+Drive）
// 重新武装，不会因残留 SpeedState.locked 在同拍立刻二次锁死。
func TestStallRearmWithNonZeroTargetDoesNotRetrip(t *testing.T) {
	c := Config{
		DefaultMode: MODE_RC,
		Chassis:     CHASSIS_ARCADE,
		MaxLevel:    90,
		Speed: SpeedConfig{
			Enabled:     true,
			MaxPulsesL:  300,
			MaxPulsesR:  300,
			MinPWM:      5,
			Kp:          200,
			Ki:          50,
			SlewLimit:   100,
			StallPWM:    60,
			StallCycles: 2,
		},
	}
	st := NewState(c)
	st.Level = 80
	Arm(&st)

	// 连续两拍满油门且编码器为 0 -> 触发 FAILSAFE_STALL
	in := Inputs{
		PS2:      PS2Input{Attempted: true, Present: true, LY: 100},
		EncValid: true,
	}
	for i := 0; i < 2; i++ {
		Update(&st, in, c, int64(i*50))
	}
	if st.Armed || !st.Failsafe || st.Reason != FAILSAFE_STALL {
		t.Fatalf("expected FAILSAFE_STALL, got armed=%v fs=%v reason=%v", st.Armed, st.Failsafe, st.Reason)
	}
	if st.Speed.Locked() {
		t.Fatal("expected SpeedState.locked cleared on stall failsafe transition")
	}

	// 紧接着下一拍在摇杆仍推满时按 START 重武装 -> 不得立刻再次触发 FAILSAFE_STALL
	rearmIn := Inputs{
		PS2:      PS2Input{Attempted: true, Present: true, LY: 100, Pressed: BTN_START},
		EncValid: false,
	}
	f := Update(&st, rearmIn, c, 100)
	if !st.Armed || st.Failsafe || st.Reason != FAILSAFE_NONE {
		t.Fatalf("stall re-tripped on rearm: armed=%v fs=%v reason=%v", st.Armed, st.Failsafe, st.Reason)
	}
	if f.Left <= 0 || f.Right <= 0 {
		t.Fatalf("expected positive wheel targets after rearm, got (%d,%d)", f.Left, f.Right)
	}
}

// TestOffboardObstacleGateConsistencyAndHysteresis 验证 P1-2 修复：
// DriveSet 与 WheelSet 在净前进/原地旋转/倒车上语义一致，且带 30mm 滞回与 FLAG_BRAKE。
func TestOffboardObstacleGateConsistencyAndHysteresis(t *testing.T) {
	c := Config{
		DefaultMode:             MODE_OFFBOARD,
		Chassis:                 CHASSIS_ARCADE,
		AllowLink:               true,
		OffboardObstacleGate:    true,
		ObstacleDistThresholdMM: 350,
		IRThrottleLimit:         0,
		LinkTimeoutMs:           500,
	}
	st := NewState(c)
	SetMode(&st, c, MODE_OFFBOARD, 0)
	Arm(&st)

	// 1. 300mm 障碍：前进被门控并置 FLAG_BRAKE + FLAG_OBSTACLE
	f := Update(&st, Inputs{
		SonarValid: true, SonarMM: 300,
		Host: HostInput{DriveSet: true, Throttle: 40, Turn: 10, LastDriveMs: 10},
	}, c, 10)
	if f.Left != 0 || f.Right != 0 || f.Flags&FLAG_BRAKE == 0 || f.Flags&FLAG_OBSTACLE == 0 {
		t.Fatalf("forward should brake on 300mm obstacle: %+v", f)
	}

	// 2. 滞回区 360mm（< 350+30）：仍保持阻塞，防抖动蹿车
	f = Update(&st, Inputs{
		SonarValid: true, SonarMM: 360,
		Host: HostInput{DriveSet: true, Throttle: 40, Turn: 0, LastDriveMs: 20},
	}, c, 20)
	if f.Left != 0 || f.Right != 0 || f.Flags&FLAG_BRAKE == 0 {
		t.Fatalf("expected hysteresis latch at 360mm: %+v", f)
	}

	// 3. 原地旋转在 DriveSet(0, 50) 与 WheelSet(50, -50) 下行为完全一致：放行脱困
	fDriveSpin := Update(&st, Inputs{
		SonarValid: true, SonarMM: 200,
		Host: HostInput{DriveSet: true, Throttle: 0, Turn: 50, LastDriveMs: 30},
	}, c, 30)
	fWheelSpin := Update(&st, Inputs{
		SonarValid: true, SonarMM: 200,
		Host: HostInput{WheelSet: true, Left: 50, Right: -50, LastDriveMs: 30},
	}, c, 30)
	if fDriveSpin.Left != 50 || fDriveSpin.Right != -50 || fWheelSpin.Left != 50 || fWheelSpin.Right != -50 {
		t.Fatalf("spin mismatch: drive=(%d,%d) wheel=(%d,%d)", fDriveSpin.Left, fDriveSpin.Right, fWheelSpin.Left, fWheelSpin.Right)
	}

	// 4. 退回到 385mm（>= 350+30）：解除锁存恢复通行
	f = Update(&st, Inputs{
		SonarValid: true, SonarMM: 385,
		Host: HostInput{DriveSet: true, Throttle: 40, Turn: 0, LastDriveMs: 40},
	}, c, 40)
	if f.Left != 40 || f.Right != 40 || f.Flags&FLAG_OBSTACLE != 0 {
		t.Fatalf("expected clear at 385mm: %+v", f)
	}

	// 5. IRThrottleLimit=0 时前向 IR 直接急停并置 FLAG_BRAKE；倒车放行脱困
	f = Update(&st, Inputs{
		IRLeft: true,
		Host:   HostInput{DriveSet: true, Throttle: 25, Turn: 30, LastDriveMs: 50},
	}, c, 50)
	if f.Left != 0 || f.Right != 0 || f.Flags&FLAG_BRAKE == 0 || f.Flags&FLAG_OBSTACLE == 0 {
		t.Fatalf("IR stop failed: %+v", f)
	}
	f = Update(&st, Inputs{
		IRLeft: true, SonarValid: true, SonarMM: 100,
		Host: HostInput{WheelSet: true, Left: -20, Right: -20, LastDriveMs: 60},
	}, c, 60)
	if f.Left != -20 || f.Right != -20 || f.Flags&FLAG_BRAKE != 0 {
		t.Fatalf("reverse should bypass obstacle brake: %+v", f)
	}

	// 6. IRThrottleLimit > 0 时将正向前进轮速限幅到上限，但保留 FLAG_OBSTACLE
	cLimit := c
	cLimit.IRThrottleLimit = 30
	f = Update(&st, Inputs{
		IRRight: true,
		Host:    HostInput{DriveSet: true, Throttle: 60, Turn: 10, LastDriveMs: 70},
	}, cLimit, 70)
	if f.Left > 30 || f.Right > 30 || f.Left <= 0 || f.Flags&FLAG_OBSTACLE == 0 || f.Flags&FLAG_BRAKE != 0 {
		t.Fatalf("IR throttle clamp failed: %+v", f)
	}
}
