// 本文件覆盖自动避障 FSM：
// 触发与扫描序列、IR 融合、45° 滞回优先、全阻塞 180°、
// yaw/超时结束转向、冷却与 disarm 复位。

package control

import "testing"

// 第一阶段的原始用例。

// 验证触发后进入 Stopping，100ms 后到 ScanSet 并对准 180°；
// 稳定结束且回波仍无效时记为 0mm（阻塞），不会当成 999mm 通畅。
func TestAvoidScanAndTurn(t *testing.T) {
	cfg := Config{ObstacleDistThresholdMM: 350, ScanSettleMs: 250, AvoidCooldownMs: 300, TankTurnSpeedPct: 50, AvoidTurnMode: AVOID_TURN_TANK, Turn45TimeoutMs: 2500, Turn90TimeoutMs: 3000, Turn180TimeoutMs: 4000}
	var st AvoidState
	in := AvoidInput{NowMs: 0, DistMM: 200, DistValid: true, Armed: true, CruiseThrottle: 50, Config: cfg}
	out := UpdateAvoid(&st, in)
	if st.Phase != AVOID_STOPPING || out.Avoiding != true {
		t.Fatalf("phase=%d out=%+v", st.Phase, out)
	}
	in.NowMs = 100
	in.DistValid = false
	out = UpdateAvoid(&st, in)
	if st.Phase != AVOID_SCAN_SET || out.SonarAngle != 180 {
		t.Fatalf("phase=%d angle=%d", st.Phase, out.SonarAngle)
	}
	in.NowMs = 350
	UpdateAvoid(&st, in) // ScanSet → ScanSettle
	if st.Phase != AVOID_SCAN_SETTLE {
		t.Fatalf("phase=%d", st.Phase)
	}
	in.NowMs = 600
	UpdateAvoid(&st, in) // ScanSettle：到位但回波仍无效，再等一帧
	if st.Phase != AVOID_SCAN_SETTLE {
		t.Fatalf("want extra echo wait, phase=%d", st.Phase)
	}
	in.NowMs = 650
	UpdateAvoid(&st, in) // 宽限期结束仍无效 → 记 0（阻塞）
	if st.Dists[0] != 0 {
		t.Fatalf("invalid echo should be blocked, dist=%d", st.Dists[0])
	}
}

// 验证 IMU 不可用时按 Turn90TimeoutMs 超时刹车并进入 Cooldown，不会无限旋转。
func TestAvoidTurnTimeFallback(t *testing.T) {
	cfg := Config{AvoidTurnMode: AVOID_TURN_TANK, TankTurnSpeedPct: 50, Turn90TimeoutMs: 3000, AvoidCooldownMs: 300}
	st := AvoidState{Phase: AVOID_TURN, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, PhaseStartMs: 0}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 3001, Armed: true, IMUOK: false, Config: cfg})
	if out.Left != 0 || out.Right != 0 {
		t.Fatalf("should stop at timeout: %+v", out)
	}
	if st.Phase != AVOID_COOLDOWN {
		t.Fatalf("phase=%d", st.Phase)
	}
}

// 验证 yaw 跨过 ±180° 后仍按累计角差结束 90° 转向（不做最短角归一化）。
func TestAvoidTurnContinuousYawBeyond180(t *testing.T) {
	cfg := Config{AvoidTurnMode: AVOID_TURN_TANK, TankTurnSpeedPct: 50, Turn90TimeoutMs: 3000, AvoidCooldownMs: 300, TurnToleranceCentiDeg: 500, YawSign: 1}
	st := AvoidState{Phase: AVOID_TURN, TurnLeft: false, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, PhaseStartMs: 0, StartYaw: 17000}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 100, Armed: true, YawCentiDeg: 26000, IMUOK: true, Config: cfg})
	if st.Phase != AVOID_COOLDOWN || out.Left != 0 || out.Right != 0 {
		t.Fatalf("phase=%d out=%+v", st.Phase, out)
	}
}

// 验证 disarm 立即复位 FSM 并输出零运动。
func TestAvoidDisarmStopsTurn(t *testing.T) {
	st := AvoidState{Phase: AVOID_TURN, PhaseStartMs: 0}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: false, Config: Config{}})
	if st.Phase != AVOID_IDLE || out.Left != 0 || out.Right != 0 {
		t.Fatalf("phase=%d out=%+v", st.Phase, out)
	}
}

// 额外的避障覆盖。

// 测试用配置：阈值 350mm、稳定 250ms、冷却 300ms、45° 滞回 100mm。
func avoidTestConfig() Config {
	return Config{
		ObstacleDistThresholdMM:   350,
		ScanSettleMs:              250,
		AvoidCooldownMs:           300,
		AvoidPrefer45HysteresisMM: 100,
		AvoidTurnMode:             AVOID_TURN_TANK,
		TankTurnSpeedPct:          50,
		ArcTurnThrottlePct:        60,
		Turn45TimeoutMs:           2500,
		Turn90TimeoutMs:           3000,
		Turn180TimeoutMs:          4000,
		TurnToleranceCentiDeg:     500,
		YawSign:                   1,
	}
}

// 验证 Idle 定速巡航；距离等于阈值可通过；无效读数不触发；IR 可单独触发。
func TestAvoidIdleCruiseAndTrigger(t *testing.T) {
	cfg := avoidTestConfig()

	var st AvoidState
	out := UpdateAvoid(&st, AvoidInput{NowMs: 0, DistMM: 500, DistValid: true, Armed: true, CruiseThrottle: 40, Config: cfg})
	if out.Avoiding || out.Throttle != 40 || out.Left != 40 || out.Right != 40 || out.SonarAngle != 90 {
		t.Fatalf("idle out=%+v", out)
	}
	if st.Phase != AVOID_IDLE {
		t.Fatalf("idle phase=%d", st.Phase)
	}

	// 距离恰好等于阈值仍视为可通行。
	var eq AvoidState
	UpdateAvoid(&eq, AvoidInput{NowMs: 0, DistMM: 350, DistValid: true, Armed: true, Config: cfg})
	if eq.Phase != AVOID_IDLE {
		t.Fatalf("threshold phase=%d", eq.Phase)
	}

	// 无效读数永不触发。
	var bad AvoidState
	UpdateAvoid(&bad, AvoidInput{NowMs: 0, DistMM: 10, DistValid: false, Armed: true, Config: cfg})
	if bad.Phase != AVOID_IDLE {
		t.Fatalf("invalid phase=%d", bad.Phase)
	}

	// 即使声呐无读数，任一 IR 见障碍（且处于巡航速度 >0）也应触发。
	var ir AvoidState
	UpdateAvoid(&ir, AvoidInput{NowMs: 0, DistValid: false, IRLeft: true, Armed: true, CruiseThrottle: 40, Config: cfg})
	if ir.Phase != AVOID_STOPPING {
		t.Fatalf("ir phase=%d", ir.Phase)
	}

	// Level==0 静止武装时，即使有 IR/声呐障碍也不应原地触发 50% 避障转向。
	var idle AvoidState
	UpdateAvoid(&idle, AvoidInput{NowMs: 0, DistValid: true, DistMM: 100, IRLeft: true, Armed: true, CruiseThrottle: 0, Config: cfg})
	if idle.Phase != AVOID_IDLE {
		t.Fatalf("zero-cruise should not trigger avoid, phase=%d", idle.Phase)
	}
}

// 验证完整扫描经过角度序列 90→180→135→45→0→90，记录各扇区距离，
// 并选择最通畅扇区设定 90° 右转（dists 最优为 index 3）。
func TestAvoidScanSequenceAndChooseStraight(t *testing.T) {
	cfg := avoidTestConfig()
	dists := [4]int32{300, 400, 600, 800} // 最优为右 90°（index 3）
	st := AvoidState{Phase: AVOID_STOPPING}
	in := AvoidInput{Armed: true, CruiseThrottle: 50, Config: cfg}

	var angles []int16
	var last int16 = -1
	var now int64
	for now = 0; now <= 5000 && st.Phase != AVOID_TURN; now += 10 {
		idx := st.AngleIndex
		if idx >= len(dists) {
			idx = len(dists) - 1
		}
		in.NowMs = now
		in.DistMM = dists[idx]
		in.DistValid = true
		out := UpdateAvoid(&st, in)
		if out.SonarAngle != last {
			angles = append(angles, out.SonarAngle)
			last = out.SonarAngle
		}
	}
	if st.Phase != AVOID_TURN {
		t.Fatalf("scan did not finish: phase=%d now=%d", st.Phase, now)
	}
	wantAngles := []int16{90, 180, 135, 45, 0, 90}
	if len(angles) != len(wantAngles) {
		t.Fatalf("angles=%v", angles)
	}
	for i := range wantAngles {
		if angles[i] != wantAngles[i] {
			t.Fatalf("angles=%v want %v", angles, wantAngles)
		}
	}
	if st.Dists != dists {
		t.Fatalf("dists=%v", st.Dists)
	}
	if st.TurnLeft || st.TargetCentiDeg != 9000 || st.TurnTimeoutMs != 3000 {
		t.Fatalf("turn=%+v", st)
	}
}

// 验证 IR 融合：左 IR 否决左侧两扇区、右 IR 否决右侧两扇区；
// 仅右 IR 时左转 90°；45° 滞回仍生效；双 IR 全阻塞转 180°。
func TestAvoidChooseIRFusion(t *testing.T) {
	cfg := avoidTestConfig()

	// 左 IR 封锁左侧两个扇区：转右 45°。
	left := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{999, 999, 999, 999}}
	UpdateAvoid(&left, AvoidInput{NowMs: 0, Armed: true, IRLeft: true, Config: cfg})
	if left.Phase != AVOID_TURN || left.TurnLeft || left.TargetCentiDeg != 4500 || left.TurnTimeoutMs != 2500 {
		t.Fatalf("left ir: %+v", left)
	}

	// 右 IR 封锁右侧两个扇区：转左 90°。
	right := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{999, 800, 999, 999}}
	UpdateAvoid(&right, AvoidInput{NowMs: 0, Armed: true, IRRight: true, Config: cfg})
	if right.Phase != AVOID_TURN || !right.TurnLeft || right.TargetCentiDeg != 9000 || right.TurnTimeoutMs != 3000 {
		t.Fatalf("right ir: %+v", right)
	}

	// 融合后的左 90° 只比左 45° 略好，正常的 45° 优先仍适用。
	pref := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{999, 950, 999, 999}}
	UpdateAvoid(&pref, AvoidInput{NowMs: 0, Armed: true, IRRight: true, Config: cfg})
	if pref.Phase != AVOID_TURN || !pref.TurnLeft || pref.TargetCentiDeg != 4500 {
		t.Fatalf("right ir prefer45: %+v", pref)
	}

	// 双 IR 全阻塞：所有扇区为 0，触发 180° 规则。
	both := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{999, 999, 999, 999}}
	UpdateAvoid(&both, AvoidInput{NowMs: 0, Armed: true, IRLeft: true, IRRight: true, Config: cfg})
	if both.Phase != AVOID_TURN || !both.TurnLeft || both.TargetCentiDeg != 18000 || both.TurnTimeoutMs != 4000 {
		t.Fatalf("both ir: %+v", both)
	}
}

// 验证 45° 优先的滞回：在容差内选 45°，差距过大保持 90°，右侧镜像同理。
func TestAvoidChoosePrefers45(t *testing.T) {
	cfg := avoidTestConfig()

	// 左 90° 最佳，但左 45° 在滞回范围内：优先 45°。
	pref := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{500, 450, 100, 100}}
	UpdateAvoid(&pref, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if pref.Phase != AVOID_TURN || !pref.TurnLeft || pref.TargetCentiDeg != 4500 {
		t.Fatalf("prefer45: %+v", pref)
	}

	// 45° 邻扇区落后超出滞回：保持 90°。
	keep := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{500, 350, 100, 100}}
	UpdateAvoid(&keep, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if keep.Phase != AVOID_TURN || !keep.TurnLeft || keep.TargetCentiDeg != 9000 {
		t.Fatalf("keep90: %+v", keep)
	}

	// 右侧镜像。
	right := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{100, 100, 450, 500}}
	UpdateAvoid(&right, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if right.Phase != AVOID_TURN || right.TurnLeft || right.TargetCentiDeg != 4500 {
		t.Fatalf("right45: %+v", right)
	}

	// 45° 扇区本身已低于障碍阈值（300 < 350）：即使在 100mm 滞回内也不得优先 45°。
	blocked45 := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{400, 300, 100, 100}}
	UpdateAvoid(&blocked45, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if blocked45.Phase != AVOID_TURN || !blocked45.TurnLeft || blocked45.TargetCentiDeg != 9000 {
		t.Fatalf("blocked45 should stay 90: %+v", blocked45)
	}
}

// 验证全阻塞时转 180°：默认向左，仅左 IR 触发时改为向右（远离障碍侧），仅右 IR 保持向左。
func TestAvoidAllBlockedTurns180(t *testing.T) {
	cfg := avoidTestConfig()

	st := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{100, 100, 100, 100}}
	UpdateAvoid(&st, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if st.Phase != AVOID_TURN || !st.TurnLeft || st.TargetCentiDeg != 18000 || st.TurnTimeoutMs != 4000 {
		t.Fatalf("default left: %+v", st)
	}

	// 仅左 IR 触发：向右转以远离左侧障碍。
	leftIR := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{100, 100, 100, 100}}
	UpdateAvoid(&leftIR, AvoidInput{NowMs: 0, Armed: true, IRLeft: true, Config: cfg})
	if leftIR.Phase != AVOID_TURN || leftIR.TurnLeft || leftIR.TargetCentiDeg != 18000 || leftIR.TurnTimeoutMs != 4000 {
		t.Fatalf("left only should turn right away from obstacle: %+v", leftIR)
	}

	// 仅右 IR 触发：保持向左转以远离右侧障碍。
	rightIR := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{100, 100, 100, 100}}
	UpdateAvoid(&rightIR, AvoidInput{NowMs: 0, Armed: true, IRRight: true, Config: cfg})
	if rightIR.Phase != AVOID_TURN || !rightIR.TurnLeft || rightIR.TargetCentiDeg != 18000 || rightIR.TurnTimeoutMs != 4000 {
		t.Fatalf("right only should turn left away from obstacle: %+v", rightIR)
	}
}

// 验证坦克转向输出：轮速反向等幅，油门/转向/舵机均保持 0。
func TestAvoidTankTurnOutput(t *testing.T) {
	cfg := avoidTestConfig()
	st := AvoidState{Phase: AVOID_TURN, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if !out.Avoiding || out.Throttle != 0 || out.Turn != 0 || out.Steering != 0 {
		t.Fatalf("tank out=%+v", out)
	}
	if out.Left != -50 || out.Right != 50 {
		t.Fatalf("tank wheels l=%d r=%d", out.Left, out.Right)
	}

	st = AvoidState{Phase: AVOID_TURN, TurnLeft: false, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if out.Left != 50 || out.Right != -50 {
		t.Fatalf("tank right wheels l=%d r=%d", out.Left, out.Right)
	}
}

// 验证弧线转向输出：油门 60、转向 ±100，阿克曼混控使内轮为 0、外轮为 60。
func TestAvoidArcTurnOutput(t *testing.T) {
	cfg := avoidTestConfig()
	cfg.AvoidTurnMode = AVOID_TURN_ARC

	st := AvoidState{Phase: AVOID_TURN, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if out.Throttle != 60 || out.Turn != -100 || out.Steering != -100 || out.Left != 0 || out.Right != 60 {
		t.Fatalf("arc left out=%+v", out)
	}

	st = AvoidState{Phase: AVOID_TURN, TurnLeft: false, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if out.Throttle != 60 || out.Turn != 100 || out.Steering != 100 || out.Left != 60 || out.Right != 0 {
		t.Fatalf("arc right out=%+v", out)
	}
}

// 验证 yaw 判据：到 target−tolerance 即刹车进 Cooldown；未到继续转；
// YawSign 取反时方向约定随之翻转。
func TestAvoidYawEndsTurn(t *testing.T) {
	cfg := avoidTestConfig()

	// 左转且 yaw 顺时针增大：-8500（0.01°）达到 9000 目标减去 500 容差。
	st := AvoidState{Phase: AVOID_TURN, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, StartYaw: 1000}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 100, Armed: true, IMUOK: true, YawCentiDeg: 1000 - 8500, Config: cfg})
	if st.Phase != AVOID_COOLDOWN || out.Left != 0 || out.Right != 0 {
		t.Fatalf("yaw done phase=%d out=%+v", st.Phase, out)
	}

	// 尚未到达目标：继续转向。
	st = AvoidState{Phase: AVOID_TURN, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, StartYaw: 1000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 100, Armed: true, IMUOK: true, YawCentiDeg: 1000 - 4000, Config: cfg})
	if st.Phase != AVOID_TURN || out.Left != -50 || out.Right != 50 {
		t.Fatalf("yaw mid phase=%d out=%+v", st.Phase, out)
	}

	// 负 YawSign 反转右转的 yaw 方向约定。
	cfg.YawSign = -1
	st = AvoidState{Phase: AVOID_TURN, TurnLeft: false, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, StartYaw: 1000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 100, Armed: true, IMUOK: true, YawCentiDeg: 1000 - 9000, Config: cfg})
	if st.Phase != AVOID_COOLDOWN || out.Left != 0 || out.Right != 0 {
		t.Fatalf("yaw inverted phase=%d out=%+v", st.Phase, out)
	}
}

// 验证冷却：未满继续刹停且 Avoiding=true；满后回 Idle，下一 tick 恢复巡航。
func TestAvoidCooldownReturnsToIdle(t *testing.T) {
	cfg := avoidTestConfig()
	st := AvoidState{Phase: AVOID_COOLDOWN, CooldownStartMs: 1000, PhaseStartMs: 1000}

	out := UpdateAvoid(&st, AvoidInput{NowMs: 1299, Armed: true, CruiseThrottle: 40, Config: cfg})
	if st.Phase != AVOID_COOLDOWN || !out.Avoiding || out.Left != 0 || out.Right != 0 || out.Brake {
		t.Fatalf("cooldown late phase=%d out=%+v", st.Phase, out)
	}

	// 刚进入 Cooldown 前 AVOID_TURN_BRAKE_MS 内应保持短路刹车，压低转向惯性过冲。
	early := UpdateAvoid(&st, AvoidInput{NowMs: 1000 + AVOID_TURN_BRAKE_MS - 1, Armed: true, CruiseThrottle: 40, Config: cfg})
	if !early.Brake || !early.Avoiding {
		t.Fatalf("cooldown early brake want true: %+v", early)
	}

	out = UpdateAvoid(&st, AvoidInput{NowMs: 1300, Armed: true, DistMM: 999, DistValid: true, CruiseThrottle: 40, Config: cfg})
	if st.Phase != AVOID_IDLE || out.Avoiding || out.Left != 0 || out.Right != 0 {
		t.Fatalf("cooldown end phase=%d out=%+v", st.Phase, out)
	}

	out = UpdateAvoid(&st, AvoidInput{NowMs: 1310, Armed: true, DistMM: 999, DistValid: true, CruiseThrottle: 40, Config: cfg})
	if st.Phase != AVOID_IDLE || out.Avoiding || out.Throttle != 40 || out.Left != 40 || out.Right != 40 {
		t.Fatalf("resume phase=%d out=%+v", st.Phase, out)
	}
}

// 验证 disarm 清空全部 FSM 状态、零运动且声呐回中。
func TestAvoidDisarmResetsEverything(t *testing.T) {
	st := AvoidState{
		Phase:          AVOID_TURN,
		AngleIndex:     3,
		Dists:          [4]int32{1, 2, 3, 4},
		TurnLeft:       true,
		TargetCentiDeg: 18000,
		TurnTimeoutMs:  4000,
		PhaseStartMs:   10,
		StartYaw:       1234,
	}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 20, Armed: false, Config: avoidTestConfig()})
	if st != (AvoidState{}) || out.Avoiding || out.Throttle != 0 || out.Turn != 0 ||
		out.Left != 0 || out.Right != 0 || out.Steering != 0 {
		t.Fatalf("disarm state=%+v out=%+v", st, out)
	}
	if out.SonarAngle != SONAR_CENTER_DEG {
		t.Fatalf("disarm sonar=%d", out.SonarAngle)
	}
}

// 验证 ResetAvoid 把全部字段清零。
func TestResetAvoid(t *testing.T) {
	st := AvoidState{Phase: AVOID_COOLDOWN, CooldownStartMs: 50}
	ResetAvoid(&st)
	if st != (AvoidState{}) {
		t.Fatalf("reset=%+v", st)
	}
}

// 无效扇区记 0 后不得被选成“最通畅”；全无效则 180°。
func TestAvoidInvalidEchoNotChosenAsClear(t *testing.T) {
	cfg := avoidTestConfig()

	allMiss := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{0, 0, 0, 0}}
	UpdateAvoid(&allMiss, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if allMiss.Phase != AVOID_TURN || allMiss.TargetCentiDeg != 18000 {
		t.Fatalf("all invalid should turn 180: %+v", allMiss)
	}

	// 只有右前 45° 有有效距离，其余缺失：应右转 45°，而不是朝 999 占位。
	one := AvoidState{Phase: AVOID_CHOOSE, Dists: [4]int32{0, 0, 600, 0}}
	UpdateAvoid(&one, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if one.Phase != AVOID_TURN || one.TurnLeft || one.TargetCentiDeg != 4500 {
		t.Fatalf("should prefer valid 45° right: %+v", one)
	}
}

// DistValid 时到位即可采样，不必再空等超声宽限期。
func TestAvoidSettleSamplesWhenEchoValid(t *testing.T) {
	cfg := avoidTestConfig()
	st := AvoidState{Phase: AVOID_SCAN_SETTLE, AngleIndex: 2, PhaseStartMs: 0}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 250, DistMM: 420, DistValid: true, Armed: true, Config: cfg})
	if st.Phase != AVOID_SCAN_SAMPLE || st.Dists[2] != 420 {
		t.Fatalf("phase=%d dists=%v out=%+v", st.Phase, st.Dists, out)
	}
}

// 验证 Auto Idle 巡航时的 IMU PI 航向保持：右偏向左纠偏、左偏向右纠偏、死区内保持积分、避障后重锁新航向。
func TestAvoidHeadingHoldCorrectionAndIntegral(t *testing.T) {
	cfg := avoidTestConfig()
	cfg.Chassis = CHASSIS_ARCADE
	cfg.HeadingHoldKp = 200
	cfg.HeadingHoldKi = 50
	cfg.HeadingHoldDeadbandCentiDeg = 100 // 1.0°
	cfg.HeadingHoldMaxTurn = 25

	var st AvoidState
	// 第 1 拍锁定当前航向 1000 (10.0°)，输出零转向
	in := AvoidInput{NowMs: 0, DistMM: 1000, DistValid: true, Armed: true, IMUOK: true, YawCentiDeg: 1000, CruiseThrottle: 30, Config: cfg}
	out := UpdateAvoid(&st, in)
	if !st.CruiseYawSet || st.CruiseYaw != 1000 || out.Turn != 0 || out.Left != 30 || out.Right != 30 {
		t.Fatalf("lock tick failed: st=%+v out=%+v", st, out)
	}

	// 车向右偏 10° (Yaw=2000, delta=+1000) -> 应输出负 Turn 向左纠偏 (Left < Right)
	in.NowMs = 10
	in.YawCentiDeg = 2000
	out = UpdateAvoid(&st, in)
	if out.Turn >= 0 || out.Left >= out.Right {
		t.Fatalf("expected left correction on right drift: out=%+v", out)
	}

	// 连续右偏多拍，积分应累积并保持负偏置；回到死区内 (Yaw=1050, 偏 0.5°) 后 P=0 但积分偏置保留
	for i := 2; i <= 40; i++ {
		in.NowMs = int64(i * 10)
		in.YawCentiDeg = 1800
		UpdateAvoid(&st, in)
	}
	in.NowMs = 410
	in.YawCentiDeg = 1050
	out = UpdateAvoid(&st, in)
	if out.Turn >= 0 {
		t.Fatalf("expected learned integral trim to hold inside deadband: turn=%d int=%d", out.Turn, st.CruiseIntegral)
	}

	// 避障复位后应解锁并在下一巡航拍重新锁定新航向
	ResetAvoid(&st)
	in.NowMs = 500
	in.YawCentiDeg = 5500
	out = UpdateAvoid(&st, in)
	if !st.CruiseYawSet || st.CruiseYaw != 5500 || out.Turn != 0 {
		t.Fatalf("re-lock after ResetAvoid failed: st=%+v out=%+v", st, out)
	}

	// 未接 IMU (IMUOK=false) 时必须安全退化：清空航向锁与积分，直通 Left=Right=cruise
	in.NowMs = 510
	in.IMUOK = false
	in.YawCentiDeg = 9999
	out = UpdateAvoid(&st, in)
	if st.CruiseYawSet || st.CruiseIntegral != 0 || out.Turn != 0 || out.Left != 30 || out.Right != 30 {
		t.Fatalf("IMU absent fallback failed: st=%+v out=%+v", st, out)
	}
}

// TestAvoidHeadingHoldDampingSuppressesFishtail 用 TT 实测差速偏航动力学
// （K_omega≈6.2(°/s)/turn，滞后 τ=120ms，20ms IMU 采样，左右轮固有偏差 +3 turn）
// 闭环对比旧参数（Kp=180/Ki=25/Kd=0 + 50ms 保持）与新参数（Kp=65/Ki=8/Kd=80 + 10ms 刷新），
// 验证新参数显著抑制过冲与左右甩尾，并在稳态收敛到目标航向附近。
func TestAvoidHeadingHoldDampingSuppressesFishtail(t *testing.T) {
	sim := func(kp, ki, kd, db int32, maxTurn int16, pwmHoldTicks int) (maxAbsDeg float64, zeroCrossings int, finalAbsDeg float64) {
		cfg := avoidTestConfig()
		cfg.Chassis = CHASSIS_ARCADE
		cfg.HeadingHoldKp = kp
		cfg.HeadingHoldKi = ki
		cfg.HeadingHoldKd = kd
		cfg.HeadingHoldDeadbandCentiDeg = db
		cfg.HeadingHoldMaxTurn = maxTurn

		var st AvoidState
		// 初始锁在 0°，施加 10° 扰动并叠加左右电机固有偏航扰动 (+3 turn)
		UpdateAvoid(&st, AvoidInput{NowMs: 0, DistMM: 1000, DistValid: true, Armed: true, IMUOK: true, YawCentiDeg: 0, CruiseThrottle: 30, Config: cfg})

		yawDeg := 10.0
		omegaDegS := 0.0
		sampledYaw := int32(yawDeg * 100)
		heldTurn := 0.0
		prevSign := 1

		const dt = 0.01
		const tau = 0.12
		const kOmega = 6.2
		const motorBiasTurn = 3.0

		for tick := 1; tick <= 400; tick++ {
			if tick%2 == 0 {
				sampledYaw = int32(yawDeg * 100)
			}
			out := UpdateAvoid(&st, AvoidInput{
				NowMs:          int64(tick * 10),
				DistMM:         1000,
				DistValid:      true,
				Armed:          true,
				IMUOK:          true,
				YawCentiDeg:    sampledYaw,
				CruiseThrottle: 30,
				Config:         cfg,
			})
			if tick%pwmHoldTicks == 0 {
				heldTurn = float64(out.Turn)
			}
			// 一阶惯性偏航动力学 + 电机固有偏置
			targetOmega := (heldTurn + motorBiasTurn) * kOmega
			omegaDegS += (targetOmega - omegaDegS) * (dt / tau)
			yawDeg += omegaDegS * dt

			if tick > 50 {
				absY := yawDeg
				if absY < 0 {
					absY = -absY
				}
				if absY > maxAbsDeg {
					maxAbsDeg = absY
				}
			}
			sign := 0
			if yawDeg > 1.0 {
				sign = 1
			} else if yawDeg < -1.0 {
				sign = -1
			}
			if sign != 0 && sign != prevSign {
				zeroCrossings++
				prevSign = sign
			}
		}
		if yawDeg < 0 {
			finalAbsDeg = -yawDeg
		} else {
			finalAbsDeg = yawDeg
		}
		return maxAbsDeg, zeroCrossings, finalAbsDeg
	}

	oldPeak, oldZC, _ := sim(180, 25, 0, 100, 25, 5)
	newPeak, newZC, newFinal := sim(85, 15, 90, 150, 15, 1)
	t.Logf("old PI(180,25,0)+50ms: peak=%.2f° zc=%d | new PID(85,15,90)+10ms: peak=%.2f° zc=%d final=%.2f°",
		oldPeak, oldZC, newPeak, newZC, newFinal)

	if newZC >= oldZC || newZC > 1 {
		t.Fatalf("expected new damped PID to eliminate fishtailing: oldZC=%d newZC=%d (oldPeak=%.2f newPeak=%.2f)",
			oldZC, newZC, oldPeak, newPeak)
	}
	if newFinal > 2.5 {
		t.Fatalf("expected tight steady-state convergence: newPeak=%.2f newFinal=%.2f",
			newPeak, newFinal)
	}
}
