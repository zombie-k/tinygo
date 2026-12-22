// 本文件覆盖模式仲裁与按键：
// 手动/循迹/自动/Link 的输出与安全门控、START/SELECT/模式键/速度档行为，
// 以及非法模式回退。

package control

import "testing"

// 第一阶段的原始用例。

// 验证手动映射：油门=LY*level/100=45，转向=LX*SteeringGainPct/100=100。
func TestManualLevelAndTurn(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_SONAR_SERVO, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, SteeringGainPct: 100, IRThrottleLimit: 30, SteerServo: ServoConfig{}}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, LY: 90, LX: 100, RX: 0}, NowMs: 0}
	st.Level = 50
	f := Update(&st, in, cfg, 0)
	if f.Throttle != 45 || f.Turn != 100 {
		t.Fatalf("throttle=%d turn=%d", f.Throttle, f.Turn)
	}
}

// 验证线在左（负误差）时循迹转向为负，即向左修正。
func TestLineLeftTurnsLeft(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_LINE, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, Line: LineConfig{Kp: 300, Kd: 0, LostMs: 200, LostPolicy: LOST_LINE_SEARCH_THEN_STOP}}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	st.Level = 50
	in := Inputs{NowMs: 0, Line: [5]bool{true, false, false, false, false}, PS2: PS2Input{Attempted: true, Present: true}}
	f := Update(&st, in, cfg, 0)
	if f.Turn >= 0 {
		t.Fatalf("turn=%d", f.Turn)
	}
}

// 验证未武装时 ApplySafety 清零所有运动输出。
func TestSafetyGate(t *testing.T) {
	st := NewState(Config{MaxLevel: 90})
	f := ApplySafety(&st, DriveFrame{Left: 80, Right: 80, Throttle: 80, Steering: 50})
	if f.Left != 0 || f.Right != 0 || f.Throttle != 0 || f.Steering != 0 {
		t.Fatalf("%+v", f)
	}
}

// 第三阶段的原始用例。

// 验证 PS2 连续 3 次失败后 disarm，且循迹帧被门控清零。
func TestUpdateSafetyPS2LossStopsLine(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_LINE, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	st.PS2EverConnected = true
	st.Level = 50
	in := Inputs{NowMs: 0, PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		Update(&st, in, cfg, int64(i*50))
	}
	f := Update(&st, Inputs{NowMs: 200, Line: [5]bool{true, false, false, false, false}, PS2: PS2Input{Attempted: true, Present: false}}, cfg, 200)
	if st.Armed || f.Left != 0 || f.Right != 0 {
		t.Fatalf("armed=%v frame=%+v", st.Armed, f)
	}
}

// 验证 SELECT 为电平触发急停，按下即 disarm。
func TestUpdateSELECTStops(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{NowMs: 0, PS2: PS2Input{Attempted: true, Present: true, Buttons: 0x0001}}
	Update(&st, in, cfg, 0)
	if st.Armed {
		t.Fatal("SELECT should disarm")
	}
}

// 手动模式。

// 验证手动增益与 IR 限速：前进被限到 30，倒车不限；转向=LX*50/100；
// RX=+90（右推）映射声呐 9°；IR 触发置 FLAG_OBSTACLE。
func TestManualGainAndIRClamp(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_IR | CAP_SONAR_SERVO, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, SteeringGainPct: 50, IRThrottleLimit: 30}
	st := NewState(cfg)
	st.Armed = true
	st.Level = 90

	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, LY: 90, LX: 100, RX: 90}, IRLeft: true}
	f := Update(&st, in, cfg, 0)
	if f.Throttle != 30 {
		t.Fatalf("IR must clamp forward throttle to 30, got %d", f.Throttle)
	}
	if f.Turn != 50 {
		t.Fatalf("turn=%d, want LX*SteeringGainPct/100=50", f.Turn)
	}
	if f.Steering != 50 {
		t.Fatalf("steering=%d, want 50", f.Steering)
	}
	if f.SonarAngle != 9 {
		t.Fatalf("sonar angle=%d, want 9 for RX=90", f.SonarAngle)
	}
	if f.Flags&FLAG_OBSTACLE == 0 {
		t.Fatal("IR trigger should set FLAG_OBSTACLE")
	}

	// 倒车不受前向 IR 限速影响。
	in.IRLeft = false
	in.IRRight = true
	in.PS2.LY = -90
	in.PS2.LX = 0
	f = Update(&st, in, cfg, 10)
	if f.Throttle != -81 {
		t.Fatalf("reverse throttle=%d, want -81", f.Throttle)
	}
}

// 验证 RX→声呐水平扫角分段线性：-100/-90/0/90/100 对应 180/171/90/9/0（左推看左，右推看右）；
// 无 CAP_SONAR_SERVO 时恒为 90°；RY 为安全 no-op。
func TestManualSonarAngleMapping(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_SONAR_SERVO, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, SteeringGainPct: 100}
	cases := []struct {
		rx   int16
		want int16
	}{
		{-100, 180},
		{-90, 171},
		{0, 90},
		{90, 9},
		{100, 0},
	}
	for _, c := range cases {
		st := NewState(cfg)
		st.Armed = true
		in := Inputs{PS2: PS2Input{Attempted: true, Present: true, RX: c.rx, RY: 100}}
		f := Update(&st, in, cfg, 0)
		if f.SonarAngle != c.want {
			t.Errorf("RX=%d angle=%d, want %d", c.rx, f.SonarAngle, c.want)
		}
	}

	// 无 CAP_SONAR_SERVO 时保持 90° no-op
	noSonar := Config{MaxLevel: 90, SteeringGainPct: 100}
	st := NewState(noSonar)
	st.Armed = true
	f := Update(&st, Inputs{PS2: PS2Input{Attempted: true, Present: true, RX: -100}}, noSonar, 0)
	if f.SonarAngle != SONAR_CENTER_DEG {
		t.Fatalf("without CAP_SONAR_SERVO angle=%d, want 90", f.SonarAngle)
	}
}

// 循迹模式。

// 验证 SearchThenStop：搜索期半速，超过窗口停车但保持武装，找回后恢复满速。
func TestLineLostLineSearchThenStop(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_LINE, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, Line: LineConfig{Kp: 300, LostMs: 200, LostPolicy: LOST_LINE_SEARCH_THEN_STOP}}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	st.Level = 50
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 25 || f.Left != 25 || f.Right != 25 {
		t.Fatalf("search should run at level/2: %+v", f)
	}
	if st.Line.Active || f.Flags&FLAG_LINE_ACTIVE != 0 {
		t.Fatalf("lost line must not be active: %+v", st.Line)
	}
	if f.SonarAngle != 90 {
		t.Fatalf("line sonar angle=%d, want 90", f.SonarAngle)
	}

	f = Update(&st, in, cfg, 250)
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 || f.Turn != 0 || f.Steering != 0 {
		t.Fatalf("lost line past window must stop: %+v", f)
	}
	if !st.Armed || st.Failsafe {
		t.Fatalf("line stop must not disarm: %+v", st.Safety)
	}

	// 重新看到线后恢复。
	in.Line = [5]bool{false, false, true, false, false}
	f = Update(&st, in, cfg, 260)
	if f.Throttle != 50 || f.Left != 50 || f.Right != 50 {
		t.Fatalf("recovery throttle=%d wheels=%d/%d", f.Throttle, f.Left, f.Right)
	}
	if f.Flags&FLAG_LINE_ACTIVE == 0 {
		t.Fatal("active line should set FLAG_LINE_ACTIVE")
	}
}

// 验证 Continue 策略：超过搜索窗口仍保持半速继续搜索。
func TestLineLostLineContinue(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_LINE, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, Line: LineConfig{Kp: 300, LostMs: 200, LostPolicy: LOST_LINE_CONTINUE}}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	st.Level = 50
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	Update(&st, in, cfg, 0)
	f := Update(&st, in, cfg, 250)
	if f.Throttle != 25 || f.Left != 25 {
		t.Fatalf("continue policy must keep searching: %+v", f)
	}
}

// 验证 Stop 策略在丢线当 tick 就停车（不等待搜索窗口）。
func TestLineLostLineStopIsImmediate(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_LINE, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, Line: LineConfig{Kp: 300, LostMs: 200, LostPolicy: LOST_LINE_STOP}}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_LINE
	st.Armed = true
	st.Level = 50
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 {
		t.Fatalf("stop policy must stop as soon as the line is lost: %+v", f)
	}
}

// 自动模式。

// 验证 Auto：Idle 按 level 定速巡航且无标志；IR 触发后进入 Stopping，
// FSM 独占轮子并置 Avoiding+Obstacle 标志。
func TestAutoCruiseAndAvoid(t *testing.T) {
	cfg := Config{
		Caps: CAP_STEER_SERVO | CAP_AUTO_AVOID | CAP_IR, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90,
		Avoid: AvoidConfig{
			ObstacleDistThresholdMM: 350, ScanSettleMs: 250, CooldownMs: 300,
			TankTurnSpeedPct: 50,
			Turn45TimeoutMs:  2500, Turn90TimeoutMs: 3000, Turn180TimeoutMs: 4000,
			TurnToleranceCentiDeg: 500,
		},
	}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_AVOID
	st.Armed = true
	st.Level = 60
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 60 || f.Left != 60 || f.Right != 60 {
		t.Fatalf("auto cruise should run at level: %+v", f)
	}
	if f.SonarAngle != 90 {
		t.Fatalf("auto idle sonar angle=%d, want 90", f.SonarAngle)
	}
	if f.Flags&FLAG_AVOIDING != 0 || f.Flags&FLAG_OBSTACLE != 0 {
		t.Fatalf("unexpected flags %08b", f.Flags)
	}

	in.IRLeft = true
	f = Update(&st, in, cfg, 10)
	if st.Avoid.Phase != AVOID_STOPPING {
		t.Fatalf("IR must trigger avoidance, phase=%d", st.Avoid.Phase)
	}
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 {
		t.Fatalf("avoidance must own the wheels: %+v", f)
	}
	if f.Flags&FLAG_AVOIDING == 0 || f.Flags&FLAG_OBSTACLE == 0 {
		t.Fatalf("flags=%08b, want avoiding+obstacle", f.Flags)
	}
	if f.SonarAngle != 90 {
		t.Fatalf("stopping sonar angle=%d, want 90", f.SonarAngle)
	}
}

// 验证未武装的 Auto 不驱动轮子，并把避障 FSM 复位回 Idle。
func TestAutoDisarmedStops(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_AUTO_AVOID, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, Avoid: AvoidConfig{ObstacleDistThresholdMM: 350}}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_AVOID
	st.Level = 60 // 故意不武装
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 {
		t.Fatalf("disarmed auto must stop: %+v", f)
	}
	if st.Avoid.Phase != AVOID_IDLE {
		t.Fatalf("disarmed auto must reset the FSM, phase=%d", st.Avoid.Phase)
	}
}

// 验证 Auto 下 PS2 掉线：disarm、锁存 PS2Lost、帧清零并复位避障 FSM。
func TestUpdateAutoDisarmOnPS2Loss(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_AUTO_AVOID, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90, StopOnLinkLoss: true, Avoid: AvoidConfig{ObstacleDistThresholdMM: 350}}
	st := NewState(cfg)
	st.Mode = MODE_AUTO_AVOID
	st.Armed = true
	st.PS2EverConnected = true
	st.Level = 50
	bad := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		Update(&st, bad, cfg, int64(i*50))
	}
	f := Update(&st, Inputs{NowMs: 200, IRLeft: true, PS2: PS2Input{Attempted: true, Present: false}}, cfg, 200)
	if st.Armed || !st.Failsafe || st.Reason != FAILSAFE_PS2_LOST {
		t.Fatalf("auto PS2 loss state=%+v", st.Safety)
	}
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 || f.Turn != 0 || f.Steering != 0 {
		t.Fatalf("auto PS2 loss must stop: %+v", f)
	}
	if st.Avoid.Phase != AVOID_IDLE {
		t.Fatalf("auto PS2 loss must reset the FSM, phase=%d", st.Avoid.Phase)
	}
}

// Offboard 模式。

// 验证 Link 驾驶：DriveSet 按底盘混控，WheelSet 直接给轮速，
// 无命令时全零，SonarAngle=-1 表示不动舵机。
func TestLinkDriveAndWheel(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_OFFBOARD, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = MODE_OFFBOARD
	st.Armed = true

	in := Inputs{Host: HostInput{DriveSet: true, Throttle: 50, Turn: 10}}
	f := Update(&st, in, cfg, 0)
	if f.Throttle != 50 || f.Turn != 10 || f.Steering != 10 {
		t.Fatalf("link drive: %+v", f)
	}
	if f.Left != 50 || f.Right != 45 {
		t.Fatalf("link drive wheels=%d/%d, want 50/45", f.Left, f.Right)
	}
	if f.SonarAngle != -1 {
		t.Fatalf("link sonar angle=%d, want -1 (no change)", f.SonarAngle)
	}

	in.Host = HostInput{WheelSet: true, Left: 20, Right: -20}
	f = Update(&st, in, cfg, 10)
	if f.Left != 20 || f.Right != -20 || f.Throttle != 0 || f.Turn != 0 {
		t.Fatalf("link wheel: %+v", f)
	}

	in.Host = HostInput{}
	f = Update(&st, in, cfg, 20)
	if f.Throttle != 0 || f.Turn != 0 || f.Left != 0 || f.Right != 0 || f.Steering != 0 {
		t.Fatalf("link without a command must stop: %+v", f)
	}
}

// 验证 Offboard 阿克曼零油门纯转向自动用后轮差速原地转（前轮回中且不改写 st.Steer），
// 有油门时保持正常阿克曼前轮打角。
func TestLinkAckermannZeroThrottleInPlaceTurn(t *testing.T) {
	cfg := Config{Caps: CAP_STEER_SERVO | CAP_OFFBOARD, DefaultSteer: STEER_ACKERMANN, MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = MODE_OFFBOARD
	st.Armed = true

	// 零油门纯转向：后轮差速原地转，前轮回中（Steering=0），st.Steer 保持 AK
	f := Update(&st, Inputs{Host: HostInput{DriveSet: true, Throttle: 0, Turn: 40}}, cfg, 0)
	if f.Left != 40 || f.Right != -40 || f.Steering != 0 {
		t.Fatalf("zero-throttle turn = L:%d R:%d S:%d, want 40/-40/0", f.Left, f.Right, f.Steering)
	}
	if st.Steer != STEER_ACKERMANN {
		t.Fatalf("st.Steer mutated to %d, want STEER_ACKERMANN", st.Steer)
	}

	// 有油门时恢复正常阿克曼前轮打角
	f = Update(&st, Inputs{Host: HostInput{DriveSet: true, Throttle: 50, Turn: 10}}, cfg, 10)
	if f.Left != 50 || f.Right != 45 || f.Steering != 10 {
		t.Fatalf("nonzero-throttle turn = L:%d R:%d S:%d, want 50/45/10", f.Left, f.Right, f.Steering)
	}

	// 零油门零转向保持全零
	f = Update(&st, Inputs{Host: HostInput{DriveSet: true, Throttle: 0, Turn: 0}}, cfg, 20)
	if f.Left != 0 || f.Right != 0 || f.Steering != 0 {
		t.Fatalf("zero/zero = %+v, want all zero", f)
	}
}

// 验证 Offboard 下 START 被忽略：模式与武装状态都不变（上位机负责武装）。
func TestLinkStartIgnored(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = MODE_OFFBOARD
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BTN_START}}
	Update(&st, in, cfg, 0)
	if st.Mode != MODE_OFFBOARD || !st.Armed {
		t.Fatalf("START must be ignored in Link: mode=%d armed=%v", st.Mode, st.Armed)
	}
}

// 验证 Offboard 下模式键退出并 disarm；未具备对应能力位时 L2/R1 与 □ 均被忽略以防误退 Offboard。
func TestLinkModeKeyExits(t *testing.T) {
	cases := []struct {
		name      string
		key       uint16
		caps      Caps
		want      Mode
		wantArmed bool
	}{
		{"L1 to manual", BTN_L1, CAP_OFFBOARD, MODE_RC, false},
		{"L2 to line", BTN_L2, CAP_OFFBOARD | CAP_LINE, MODE_AUTO_LINE, false},
		{"L2 without line stays in link", BTN_L2, CAP_OFFBOARD, MODE_OFFBOARD, true},
		{"R1 to auto", BTN_R1, CAP_OFFBOARD | CAP_AUTO_AVOID, MODE_AUTO_AVOID, false},
		{"R1 without auto stays in link", BTN_R1, CAP_OFFBOARD, MODE_OFFBOARD, true},
		{"Square stays in link", BTN_SQUARE, CAP_OFFBOARD | CAP_AUTO_AVOID, MODE_OFFBOARD, true},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			cfg := Config{Caps: c.caps, MaxLevel: 90}
			st := NewState(cfg)
			st.Mode = MODE_OFFBOARD
			st.Armed = true
			st.LinkStartMs = 0
			in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: c.key}}
			Update(&st, in, cfg, 0)
			if st.Mode != c.want || st.Armed != c.wantArmed {
				t.Fatalf("mode=%d armed=%v, want mode=%d armed=%v", st.Mode, st.Armed, c.want, c.wantArmed)
			}
		})
	}
}

// 验证未武装状态下循迹不会积累 PID 积分或提前耗尽丢线窗口。
func TestUpdateLineDisarmedDoesNotWindUp(t *testing.T) {
	cfg := Config{
		DefaultMode: MODE_AUTO_LINE,
		Caps:        CAP_LINE,
		MaxLevel:    90,
		Line: LineConfig{
			Kp:          300,
			Ki:          100,
			Kd:          800,
			MaxIntegral: 100000,
			LostMs:      200,
			LostPolicy:  LOST_LINE_SEARCH_THEN_STOP,
		},
	}
	st := NewState(cfg)
	st.Level = 50
	// 未武装、无黑线静置 500ms（超过 LineLostMs=200ms）
	for ms := int64(0); ms <= 500; ms += 10 {
		Update(&st, Inputs{}, cfg, ms)
	}
	if st.PID.integral != 0 || st.Line.Lost {
		t.Fatalf("disarmed line state polluted: integral=%d lost=%v", st.PID.integral, st.Line.Lost)
	}
}

// 验证 Offboard 下 SELECT：急停锁存 Disarmed、退出到 RC，且帧被清零。
func TestLinkSelectExitsAndStops(t *testing.T) {
	cfg := Config{Caps: CAP_OFFBOARD, MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = MODE_OFFBOARD
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Buttons: BTN_SELECT}}
	f := Update(&st, in, cfg, 0)
	if st.Mode != MODE_RC {
		t.Fatalf("SELECT must exit Link, mode=%d", st.Mode)
	}
	if st.Armed || !st.Failsafe || st.Reason != FAILSAFE_DISARMED {
		t.Fatalf("SELECT must latch Disarmed: %+v", st.Safety)
	}
	if f.Left != 0 || f.Right != 0 || f.Throttle != 0 {
		t.Fatalf("SELECT frame not stopped: %+v", f)
	}
}

// 按键、模式仲裁与速度档。

// 验证 START 能清除所有锁存原因（Disarmed/PS2Lost/LinkLost/Protocol）并武装。
func TestStartClearsFailsafeAndArms(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	reasons := []FailsafeReason{FAILSAFE_DISARMED, FAILSAFE_PS2_LOST, FAILSAFE_LINK_LOST, FAILSAFE_PROTOCOL}
	for _, reason := range reasons {
		st := NewState(cfg)
		st.Failsafe = true
		st.Reason = reason
		// Attempted=false 把 START 规则与 UpdateSafety 隔离：后者允许在
		// 成功读取时自行清除 PS2Lost。
		in := Inputs{PS2: PS2Input{Present: true, Pressed: BTN_START}}
		Update(&st, in, cfg, 0)
		if !st.Armed || st.Failsafe || st.Reason != FAILSAFE_NONE {
			t.Fatalf("reason %d: START did not arm/clear: %+v", reason, st.Safety)
		}
	}
}

// 验证 SuppressStart：同一 tick 已受理上位机 Stop 时，非 Offboard 的 START 不得
// 重新武装，且必须保留 FAILSAFE_DISARMED 锁存。
func TestSuppressStartKeepsDisarmed(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Failsafe = true
	st.Reason = FAILSAFE_DISARMED
	in := Inputs{
		PS2:           PS2Input{Attempted: true, Present: true, Pressed: BTN_START},
		SuppressStart: true,
	}
	Update(&st, in, cfg, 0)
	if st.Armed {
		t.Fatal("suppressed START must not arm")
	}
	if !st.Failsafe || st.Reason != FAILSAFE_DISARMED {
		t.Fatalf("Disarmed latch lost: %+v", st.Safety)
	}
}

// 验证已武装时 START 反向切换为解除武装。
func TestStartTogglesOff(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BTN_START}}
	Update(&st, in, cfg, 0)
	if st.Armed {
		t.Fatal("START while armed should disarm")
	}
}

// 验证模式切换一律 disarm、置 FLAG_MODE_CHANGED，且切换 tick 被门控清零。
func TestModeSwitchDisarms(t *testing.T) {
	cases := []struct {
		name string
		from Mode
		key  uint16
		want Mode
	}{
		{"manual to line", MODE_RC, BTN_L2, MODE_AUTO_LINE},
		{"line to manual", MODE_AUTO_LINE, BTN_L1, MODE_RC},
		{"manual to auto", MODE_RC, BTN_R1, MODE_AUTO_AVOID},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			cfg := Config{Caps: CAP_LINE | CAP_AUTO_AVOID, MaxLevel: 90}
			st := NewState(cfg)
			st.Mode = c.from
			st.Armed = true
			st.Level = 50
			in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: c.key}}
			f := Update(&st, in, cfg, 0)
			if st.Mode != c.want {
				t.Fatalf("mode=%d, want %d", st.Mode, c.want)
			}
			if st.Armed {
				t.Fatal("mode switch must disarm")
			}
			if f.Flags&FLAG_MODE_CHANGED == 0 {
				t.Fatalf("mode change flag missing: %08b", f.Flags)
			}
			if f.Throttle != 0 || f.Left != 0 || f.Right != 0 || f.Steering != 0 {
				t.Fatalf("safety gate must zero the switch tick: %+v", f)
			}
		})
	}
}

// 验证同一 tick 同时按 START 与模式键时，切换优先且最终保持 disarm。
func TestModeSwitchWinsOverSimultaneousStart(t *testing.T) {
	cfg := Config{Caps: CAP_LINE, MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BTN_START | BTN_L2}}
	Update(&st, in, cfg, 0)
	if st.Mode != MODE_AUTO_LINE || st.Armed {
		t.Fatalf("mode=%d armed=%v; switch must win and leave the car disarmed", st.Mode, st.Armed)
	}
}

// 验证未开 CAP_AUTO_AVOID 时 R1 被忽略：模式不变且不影响武装状态。
func TestR1RequiresAllowAuto(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BTN_R1}}
	Update(&st, in, cfg, 0)
	if st.Mode != MODE_RC {
		t.Fatalf("R1 without CAP_AUTO_AVOID changed mode to %d", st.Mode)
	}
	if !st.Armed {
		t.Fatal("ignored R1 must not disarm")
	}
}

// 验证速度档：三角 +10、叉 -10、□ 清零，并在 [0,MaxLevel] 内夹紧。
func TestLevelButtons(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	press := func(key uint16, nowMs int64) {
		in.PS2.Pressed = key
		Update(&st, in, cfg, nowMs)
		in.PS2.Pressed = 0
	}

	press(BTN_TRIANGLE, 0)
	if st.Level != 10 {
		t.Fatalf("level=%d, want 10", st.Level)
	}
	press(BTN_TRIANGLE, 10)
	if st.Level != 20 {
		t.Fatalf("level=%d, want 20", st.Level)
	}
	press(BTN_CROSS, 20)
	if st.Level != 10 {
		t.Fatalf("level=%d, want 10", st.Level)
	}
	press(BTN_SQUARE, 30)
	if st.Level != 0 {
		t.Fatalf("level=%d, want 0 after SQUARE", st.Level)
	}

	st.Level = 90
	press(BTN_TRIANGLE, 40)
	if st.Level != 90 {
		t.Fatalf("level=%d, want clamp at MaxLevel 90", st.Level)
	}
	press(BTN_CROSS, 50)
	if st.Level != 80 {
		t.Fatalf("level=%d, want 80", st.Level)
	}
	press(BTN_SQUARE, 60)
	if st.Level != 0 {
		t.Fatalf("level=%d, want 0 after SQUARE", st.Level)
	}
}

// 验证未知模式回退 RC 并 disarm，帧标注新模式与 ModeChanged。
func TestUnknownModeFallsBackToManual(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = Mode(9)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	f := Update(&st, in, cfg, 0)
	if st.Mode != MODE_RC || st.Armed {
		t.Fatalf("mode=%d armed=%v", st.Mode, st.Armed)
	}
	if f.Mode != MODE_RC || f.Flags&FLAG_MODE_CHANGED == 0 {
		t.Fatalf("frame mode=%d flags=%08b", f.Mode, f.Flags)
	}
}

// 验证 SELECT 触发 Stop 的 tick 会置 FLAG_STOPPED（经 ApplySafety 保留），
// 重复 SELECT（车辆已 disarm）仍置位；无 SELECT 的 tick 不置位。
func TestSelectSetsStoppedFlag(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Buttons: BTN_SELECT}}

	f := Update(&st, in, cfg, 0)
	if f.Flags&FLAG_STOPPED == 0 {
		t.Fatalf("SELECT tick missing FLAG_STOPPED: %08b", f.Flags)
	}
	if st.Armed || !st.Failsafe || st.Reason != FAILSAFE_DISARMED {
		t.Fatalf("SELECT must latch Disarmed: %+v", st.Safety)
	}

	// 已 disarm 时再次 SELECT：Stop 幂等，但标志仍要置位，应用层据此
	// 在每个 SELECT tick 清除主机舵机覆盖。
	f = Update(&st, in, cfg, 10)
	if f.Flags&FLAG_STOPPED == 0 {
		t.Fatalf("repeated SELECT missing FLAG_STOPPED: %08b", f.Flags)
	}

	in.PS2.Buttons = 0
	f = Update(&st, in, cfg, 20)
	if f.Flags&FLAG_STOPPED != 0 {
		t.Fatalf("non-SELECT tick has FLAG_STOPPED: %08b", f.Flags)
	}
}

// 验证 State.Line.Active 每个 tick 都按 Line 输入刷新，而不是仅循迹模式：
// RC/AutoAvoid/AutoLine/Offboard 下看到线为 true、全白为 false。
func TestLineActiveTracksInputInAllModes(t *testing.T) {
	cases := []struct {
		name string
		mode Mode
	}{
		{"manual", MODE_RC},
		{"line", MODE_AUTO_LINE},
		{"auto", MODE_AUTO_AVOID},
		{"link", MODE_OFFBOARD},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			cfg := Config{
				Caps: CAP_STEER_SERVO | CAP_LINE | CAP_AUTO_AVOID | CAP_OFFBOARD, DefaultSteer: STEER_ACKERMANN,
				MaxLevel: 90, LinkTimeoutMs: 500,
			}
			st := NewState(cfg)
			st.Mode = c.mode
			st.LinkStartMs = 0
			st.Armed = true
			in := Inputs{
				PS2:  PS2Input{Attempted: true, Present: true},
				Line: [5]bool{false, false, true, false, false},
			}

			Update(&st, in, cfg, 0)
			if !st.Line.Active {
				t.Fatalf("line present but Active=false in mode %d", c.mode)
			}

			in.Line = [5]bool{}
			Update(&st, in, cfg, 10)
			if st.Line.Active {
				t.Fatalf("no line but Active=true in mode %d", c.mode)
			}
		})
	}
}

func TestAllPS2ButtonsCovers16Bits(t *testing.T) {
	var seen uint16
	for i, mask := range AllPS2Buttons {
		if mask == 0 || mask&(mask-1) != 0 {
			t.Fatalf("AllPS2Buttons[%d] = 0x%04X is not a single-bit mask", i, mask)
		}
		if seen&mask != 0 {
			t.Fatalf("duplicate mask 0x%04X in AllPS2Buttons", mask)
		}
		seen |= mask
	}
	if seen != 0xFFFF {
		t.Fatalf("AllPS2Buttons mask union = 0x%04X, want 0xFFFF", seen)
	}
}

// 验证 R2 转向策略切换（STEER_ACKERMANN ↔ STEER_ARCADE）：
// 仅 CAP_STEER_SERVO 在 MODE_RC 未武装或静止(|LY|<5)时生效；切为差速后前轮回中且支持原地转；
// 行进中(|LY|>=5)与无前轮舵机车型均安全忽略。
func TestR2SteerStrategyToggle(t *testing.T) {
	cfg := Config{
		Caps:            CAP_STEER_SERVO,
		DefaultSteer:    STEER_ACKERMANN,
		MaxLevel:        90,
		SteeringGainPct: 100,
	}
	st := NewState(cfg)
	if st.Steer != STEER_ACKERMANN {
		t.Fatalf("init steer=%d, want STEER_ACKERMANN", st.Steer)
	}

	// 未武装时按 R2 切为差速
	Update(&st, Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BTN_R2}}, cfg, 0)
	if st.Steer != STEER_ARCADE {
		t.Fatalf("disarmed R2 steer=%d, want STEER_ARCADE", st.Steer)
	}

	// 武装静止时差速原地旋转（LY=0, LX=50 -> Left=+50, Right=-50, Steering=0）
	st.Armed = true
	f := Update(&st, Inputs{PS2: PS2Input{Present: true, LY: 0, LX: 50}}, cfg, 10)
	if f.Left != 50 || f.Right != -50 || f.Steering != 0 {
		t.Fatalf("arcade in-place turn got %+v", f)
	}

	// 武装且行进中(|LY|>=5)按 R2 必须拒绝切换
	Update(&st, Inputs{PS2: PS2Input{Present: true, LY: 10, Pressed: BTN_R2}}, cfg, 20)
	if st.Steer != STEER_ARCADE {
		t.Fatalf("moving R2 must be ignored, got steer=%d", st.Steer)
	}

	// 武装且静止(|LY|<5)按 R2 切回阿克曼
	Update(&st, Inputs{PS2: PS2Input{Present: true, LY: 4, Pressed: BTN_R2}}, cfg, 30)
	if st.Steer != STEER_ACKERMANN {
		t.Fatalf("stationary R2 steer=%d, want STEER_ACKERMANN", st.Steer)
	}

	// 无 CAP_STEER_SERVO 车型按 R2 安全 no-op
	arcadeCfg := Config{MaxLevel: 90, SteeringGainPct: 100}
	st2 := NewState(arcadeCfg)
	Update(&st2, Inputs{PS2: PS2Input{Present: true, Pressed: BTN_R2}}, arcadeCfg, 0)
	if st2.Steer != STEER_ARCADE {
		t.Fatalf("non-servo R2 must stay STEER_ARCADE, got %d", st2.Steer)
	}
}

// 验证 ○ 外设回中置位 FLAG_CENTER_PERIPH + SonarAngle=90，L3/R3 安全 no-op，IMUOK 实时同步。
func TestCircleCenterAndIMUOKSync(t *testing.T) {
	cfg := Config{Caps: CAP_SONAR_SERVO | CAP_IMU, MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true

	// 按下 ○ 时即使 RX=100 也回中 90° 并置 FLAG_CENTER_PERIPH
	f := Update(&st, Inputs{
		PS2:   PS2Input{Present: true, RX: 100, Pressed: BTN_CIRCLE},
		IMUOK: true,
	}, cfg, 0)
	if f.Flags&FLAG_CENTER_PERIPH == 0 || f.SonarAngle != SONAR_CENTER_DEG {
		t.Fatalf("circle center failed: flags=%08b sonar=%d", f.Flags, f.SonarAngle)
	}
	if !st.IMUOK {
		t.Fatal("st.IMUOK should mirror in.IMUOK when CAP_IMU is set")
	}

	// L3/R3 安全 no-op，IMU 掉线同步回 false
	f = Update(&st, Inputs{
		PS2:   PS2Input{Present: true, Buttons: BTN_L3 | BTN_R3, Pressed: BTN_L3 | BTN_R3},
		IMUOK: false,
	}, cfg, 10)
	if st.IMUOK || !st.Armed || f.Flags&FLAG_CENTER_PERIPH != 0 {
		t.Fatalf("L3/R3 or IMUOK sync unexpected: imu=%v armed=%v flags=%08b", st.IMUOK, st.Armed, f.Flags)
	}
}

// TestControlHotPathZeroAllocs 是 10ms 热路径零堆分配门禁：
// 覆盖 RC / AutoLine / AutoAvoid / Offboard + 闭环速度环 + 二维云台，必须 0 allocs/op。
func TestControlHotPathZeroAllocs(t *testing.T) {
	cfg := Config{
		DefaultMode:     MODE_RC,
		Caps:            CAP_STEER_SERVO | CAP_GIMBAL | CAP_IMU | CAP_ENCODERS | CAP_LINE | CAP_IR | CAP_SONAR_SERVO | CAP_AUTO_AVOID | CAP_OFFBOARD,
		DefaultSteer:    STEER_ACKERMANN,
		MaxLevel:        90,
		SteeringGainPct: 100,
		IRThrottleLimit: 30,
		Avoid: AvoidConfig{
			ObstacleDistThresholdMM: 350,
			SonarValidWindowMs:      200,
			ScanSettleMs:            250,
			CooldownMs:              300,
			Prefer45HysteresisMM:    100,
			TankTurnSpeedPct:        50,
			Turn45TimeoutMs:         2500,
			Turn90TimeoutMs:         3000,
			Turn180TimeoutMs:        4000,
			TurnToleranceCentiDeg:   500,
			YawSign:                 1,
			Heading: HeadingHoldConfig{
				Kp:               85,
				Ki:               15,
				Kd:               90,
				DeadbandCentiDeg: 150,
				MaxTurn:          15,
			},
		},
		Line: LineConfig{
			Kp:          300,
			Kd:          800,
			MaxIntegral: 100000,
			LostMs:      200,
			LostPolicy:  LOST_LINE_SEARCH_THEN_STOP,
		},
		Gimbal: GimbalConfig{
			Pitch:           ServoConfig{MinPulseUs: AngleToPulseUs(15), MidPulseUs: AngleToPulseUs(80), MaxPulseUs: AngleToPulseUs(175)},
			Yaw:             ServoConfig{MinPulseUs: AngleToPulseUs(10), MidPulseUs: AngleToPulseUs(90), MaxPulseUs: AngleToPulseUs(170)},
			SlewDegPerTick:  2,
			ManualStepTicks: 1,
		},
		Speed: SpeedConfig{
			Enabled:      true,
			MaxPulsesL:   400,
			MaxPulsesR:   400,
			EncoderSignL: 1,
			EncoderSignR: 1,
			MinPWM:       5,
			Kp:           150,
			Ki:           50,
			SlewLimit:    25,
			StallPWM:     60,
			StallCycles:  20,
		},
		StopOnLinkLoss:       true,
		LinkTimeoutMs:        500,
		OffboardObstacleGate: true,
	}

	st := NewState(cfg)
	st.Armed = true
	st.Level = 50
	var now int64

	allocs := testing.AllocsPerRun(100, func() {
		now += 10
		st.Mode = MODE_RC
		Update(&st, Inputs{
			PS2:        PS2Input{Attempted: true, Present: true, LY: 60, LX: 20, RX: -30, Buttons: BTN_PAD_UP},
			SonarMM:    500,
			SonarValid: true,
			IMUOK:      true,
			EncValid:   true,
			EncDeltaL:  100,
			EncDeltaR:  100,
		}, cfg, now)

		now += 10
		st.Mode = MODE_AUTO_LINE
		Update(&st, Inputs{
			PS2:       PS2Input{Present: true},
			Line:      [5]bool{false, true, false, false, false},
			EncValid:  true,
			EncDeltaL: 100,
			EncDeltaR: 100,
		}, cfg, now)

		now += 10
		st.Mode = MODE_AUTO_AVOID
		Update(&st, Inputs{
			PS2:         PS2Input{Present: true},
			SonarMM:     200,
			SonarValid:  true,
			YawCentiDeg: 500,
			IMUOK:       true,
			EncValid:    true,
			EncDeltaL:   100,
			EncDeltaR:   100,
		}, cfg, now)

		now += 10
		st.Mode = MODE_OFFBOARD
		st.LinkStartMs = now
		Update(&st, Inputs{
			SonarMM:    600,
			SonarValid: true,
			Host:       HostInput{DriveSet: true, Throttle: 40, Turn: 10, LastDriveMs: now},
			EncValid:   true,
			EncDeltaL:  100,
			EncDeltaR:  100,
		}, cfg, now)
	})
	if allocs != 0 {
		t.Fatalf("control hot path allocated %.2f times/run, want 0", allocs)
	}
}

func TestLinkIRLimitPreservesRatioAndDirection(t *testing.T) {
	cfg := Config{
		Caps:                 CAP_OFFBOARD,
		DefaultSteer:         STEER_ARCADE,
		IRThrottleLimit:      30,
		OffboardObstacleGate: true,
	}
	st := NewState(cfg)
	st.Mode = MODE_OFFBOARD
	st.Armed = true

	// WheelSet(100, -50) 净前进右弧：IR 触发后必须等比缩放，不能翻转成净倒转。
	f := Update(&st, Inputs{
		IRLeft: true,
		Host:   HostInput{WheelSet: true, Left: 100, Right: -50},
	}, cfg, 0)
	if f.Left != 30 || f.Right != -15 {
		t.Fatalf("WheelSet IR limit = L:%d R:%d, want 30/-15", f.Left, f.Right)
	}
	if int32(f.Left)+int32(f.Right) <= 0 {
		t.Fatalf("WheelSet IR limit reversed net direction: L:%d R:%d", f.Left, f.Right)
	}

	// DriveSet(60, 40) -> 差速 L=100, R=20，等比缩放到 L=30, R=6。
	f = Update(&st, Inputs{
		IRRight: true,
		Host:    HostInput{DriveSet: true, Throttle: 60, Turn: 40},
	}, cfg, 10)
	if f.Left != 30 || f.Right != 6 {
		t.Fatalf("DriveSet IR limit = L:%d R:%d, want 30/6", f.Left, f.Right)
	}
}

func TestPS2R2BlockedWhileSpinningInArcade(t *testing.T) {
	cfg := Config{
		Caps:            CAP_STEER_SERVO,
		DefaultSteer:    STEER_ARCADE,
		MaxLevel:        90,
		SteeringGainPct: 100,
	}
	st := NewState(cfg)
	st.Mode = MODE_RC
	st.Armed = true
	st.Level = 50

	// LY=0, LX=100 正在差速原地高速旋转：按 R2 不得切回阿克曼。
	Update(&st, Inputs{
		PS2: PS2Input{Attempted: true, Present: true, LY: 0, LX: 100, Pressed: BTN_R2},
	}, cfg, 0)
	if st.Steer != STEER_ARCADE {
		t.Fatalf("R2 switched steer while spinning in place: got %d, want STEER_ARCADE", st.Steer)
	}

	// LY=0, LX=0 静止：按 R2 允许切换。
	Update(&st, Inputs{
		PS2: PS2Input{Attempted: true, Present: true, LY: 0, LX: 0, Pressed: BTN_R2},
	}, cfg, 10)
	if st.Steer != STEER_ACKERMANN {
		t.Fatalf("R2 failed to switch steer when stationary: got %d, want STEER_ACKERMANN", st.Steer)
	}
}
