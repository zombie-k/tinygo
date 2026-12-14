// Update 入口：按键、模式分发。
package control

// 本文件是控制器的模式仲裁入口：按键映射、模式/速度档更新、
// 各模式输出分发，以及 Safety 门控。固定顺序为
// UpdateSafety → 按键/模式/level → 模式输出 → ApplySafety。

// PS2 全部 16 个按键位掩码（控制层与应用层的唯一权威定义）。
// Buttons/Pressed 使用接收机原始 16 位线序，置位表示按下
// （驱动层的 Down/Pressed 已完成低有效取反）。
const (
	// BTN_SELECT SELECT：急停/停车，电平触发。
	BTN_SELECT uint16 = 0x0001
	// BTN_L3 L3：左摇杆按下。
	BTN_L3 uint16 = 0x0002
	// BTN_R3 R3：右摇杆按下（follow 手动模式一键云台回中）。
	BTN_R3 uint16 = 0x0004
	// BTN_START START：武装/解除武装，边沿触发。
	BTN_START uint16 = 0x0008
	// BTN_PAD_UP 十字键上（follow 手动模式云台抬头）。
	BTN_PAD_UP uint16 = 0x0010
	// BTN_PAD_RIGHT 十字键右（follow 手动模式云台右转）。
	BTN_PAD_RIGHT uint16 = 0x0020
	// BTN_PAD_DOWN 十字键下（follow 手动模式云台低头）。
	BTN_PAD_DOWN uint16 = 0x0040
	// BTN_PAD_LEFT 十字键左（follow 手动模式云台左转）。
	BTN_PAD_LEFT uint16 = 0x0080
	// BTN_L2 L2：切到循迹模式。
	BTN_L2 uint16 = 0x0100
	// BTN_R2 R2：速度档清零。
	BTN_R2 uint16 = 0x0200
	// BTN_L1 L1：切到手动模式。
	BTN_L1 uint16 = 0x0400
	// BTN_R1 R1：切到自动避障模式（需 AllowAuto）。
	BTN_R1 uint16 = 0x0800
	// BTN_TRIANGLE 三角：速度档 +10。
	BTN_TRIANGLE uint16 = 0x1000
	// BTN_CIRCLE 圆圈（follow 手动模式一键云台回中）。
	BTN_CIRCLE uint16 = 0x2000
	// BTN_CROSS 叉：速度档 -10。
	BTN_CROSS uint16 = 0x4000
	// BTN_SQUARE 方块：切到自动避障模式别名（需 AllowAuto，与 R1 等效）。
	BTN_SQUARE uint16 = 0x8000
)

// AllPS2Buttons 列出全部 16 个 PS2 按键位，供 apprun.PS2Reader 统一采样，
// 避免各层各自维护一份残缺的按键表。
var AllPS2Buttons = [16]uint16{
	BTN_SELECT,
	BTN_L3,
	BTN_R3,
	BTN_START,
	BTN_PAD_UP,
	BTN_PAD_RIGHT,
	BTN_PAD_DOWN,
	BTN_PAD_LEFT,
	BTN_L2,
	BTN_R2,
	BTN_L1,
	BTN_R1,
	BTN_TRIANGLE,
	BTN_CIRCLE,
	BTN_CROSS,
	BTN_SQUARE,
}

// LEVEL_STEP 是每次三角/叉键调整的速度档步长。
const LEVEL_STEP int16 = 10

// Update 是纯控制器每个 10ms tick 的唯一入口。nowMs 是权威时间戳
// （Inputs.NowMs 仅为只携带快照的调用方保留）。
//
// 顺序刻意固定：先跑安全状态机，再刷新循迹在线位与处理 PS2 按键/模式/
// 速度档，然后由当前模式产生一帧，最后必须经过 ApplySafety。任何模式都
// 无法绕过这道门控。SELECT 触发的 Stop 会在返回帧上置 FLAG_STOPPED。
func Update(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	prevMode := st.Mode
	UpdateSafety(st, in, cfg, nowMs)

	// Line.Active 是只读状态位，与模式无关：每 tick 都按 Line 输入刷新，
	// 使 RC/AutoAvoid/Offboard 的状态与遥测也能看到实时见线情况。AutoLine 模式
	// 随后由 UpdateLine 用同一输入再次更新，结果一致。
	st.Line.Active = lineSensorActive(in.Line)

	stopped := false
	// 接收机不存在时，其按钮状态没有意义，不能据此切换模式或武装。
	if in.PS2.Present {
		stopped = handleButtons(st, in, cfg, nowMs)
	}

	var f DriveFrame
	switch st.Mode {
	case MODE_AUTO_LINE:
		f = updateLine(st, in, cfg, nowMs)
	case MODE_AUTO_AVOID:
		f = updateAuto(st, in, cfg, nowMs)
	case MODE_OFFBOARD:
		f = updateLink(st, in, cfg)
	case MODE_RC:
		f = updateManual(st, in, cfg)
	default:
		// 模式被破坏/未知：回退 RC 并 disarm。
		SetMode(st, cfg, MODE_RC, nowMs)
		f = updateManual(st, in, cfg)
	}

	f.Mode = st.Mode
	if st.Mode != prevMode {
		f.Flags |= FLAG_MODE_CHANGED
	}
	if stopped {
		// SELECT 电平触发：即使车辆早已 disarm，每个 SELECT tick 也置位，
		// 应用层据此清除主机舵机覆盖。
		f.Flags |= FLAG_STOPPED
	}

	// 先过安全门，再跑速度环：未武装/故障时 Left/Right 已被清零，速度环
	// 只会看到零目标，不会在停车状态积累 PID 误差或误触发堵转。
	f = ApplySafety(st, f)

	// 速度环：每个 10ms tick 更新目标；只有 EncValid（50ms 新样本）才推进
	// 闭环，其余 tick 保持上一周期 PWM。闭环关闭时目标直通为 PWM，保持旧
	// 开环行为。
	st.Speed.SetTarget(f.Left, f.Right)
	if st.Speed.Enabled() {
		if in.EncValid {
			st.Speed.Update(in.EncDeltaL, in.EncDeltaR)
		}
		f.PWML, f.PWMR = st.Speed.PWM()
		if st.Speed.Locked() {
			// 堵转：撤销武装并锁存专用原因，立即复位 SpeedState 释放内部执行器锁，
			// 避免重武装首拍带非零目标时立刻二次触发 FAILSAFE_STALL；Failsafe 锁存仍由 st.Failsafe/st.Reason 保持。
			st.Armed = false
			st.Failsafe = true
			st.Reason = FAILSAFE_STALL
			st.Speed.Reset()
			f = ApplySafety(st, f)
		}
	} else if st.Speed.HasOpenLoopSlew() {
		if in.EncValid {
			st.Speed.Update(0, 0)
		}
		f.PWML, f.PWMR = st.Speed.PWM()
	} else {
		f.PWML, f.PWMR = f.Left, f.Right
	}
	return f
}

// handleButtons 应用一帧 PS2 按钮。SELECT 是电平触发且优先级最高：它是
// 急停，在 Offboard 下还会退出 Offboard，并返回 true 让 Update 在帧上置 FLAG_STOPPED。
// 其余按键都通过 Pressed 边沿触发，长按只生效一次（Pressed 必须是单 tick
// 脉冲，见 PS2Input）。in.SuppressStart 时非 Link 路径的 START 被忽略，
// 使同一 tick 的上位机 Stop 保持最终。
func handleButtons(st *State, in Inputs, cfg Config, nowMs int64) (stopped bool) {
	if in.PS2.Buttons&BTN_SELECT != 0 {
		Stop(st, nowMs)
		if st.Mode == MODE_OFFBOARD {
			// 急停直接退出 Offboard。Stop 刚保持了链路，这里由 SetMode 丢弃，
			// 之后操作员必须用 START 重新武装。
			SetMode(st, cfg, MODE_RC, nowMs)
		}
		return true
	}

	if st.Mode == MODE_OFFBOARD {
		// Offboard 下忽略 START：武装由上位机负责。模式键会退出 Offboard 并由
		// SetMode 完成 disarm；不支持 AutoAvoid 的车型（AllowAuto=false）忽略 R1/Square，
		// 避免 Arcade/follow 在 Offboard 模式下误触导致意外退回 RC。
		if mode, ok := modeKeyTarget(in.PS2.Pressed, &cfg); ok {
			SetMode(st, cfg, mode, nowMs)
		}
		return
	}

	// 同一 tick 已受理上位机 Stop（应用层置 SuppressStart）时，START 不得
	// 重新武装：停车赢过本拍。模式键/速度档不受影响（模式键本身会 disarm，
	// 速度档在未武装时无害）；Link 已在上方忽略 START。
	if in.PS2.Pressed&BTN_START != 0 && !in.SuppressStart {
		if st.Armed {
			Disarm(st)
		} else {
			// 武装代表操作员确认了当前安全状态：清除所有锁存原因与速度环内部锁。
			Arm(st)
		}
	}

	// 模式键放在 START 之后处理：同一 tick 同时按下时切换优先，并最终
	// 保持 disarm。SetMode 会停掉各模式控制器，因此切换后必须重新按 START。
	if mode, ok := modeKeyTarget(in.PS2.Pressed, &cfg); ok {
		SetMode(st, cfg, mode, nowMs)
	}

	switch {
	case in.PS2.Pressed&BTN_TRIANGLE != 0:
		stepLevel(st, cfg, LEVEL_STEP)
	case in.PS2.Pressed&BTN_CROSS != 0:
		stepLevel(st, cfg, -LEVEL_STEP)
	case in.PS2.Pressed&(BTN_R2) != 0:
		st.Level = 0
	}
	return false
}

func modeKeyTarget(pressed uint16, cfg *Config) (Mode, bool) {
	switch {
	case pressed&BTN_L1 != 0:
		return MODE_RC, true
	case pressed&BTN_L2 != 0 && !cfg.DisallowLine:
		return MODE_AUTO_LINE, true
	case pressed&(BTN_R1|BTN_SQUARE) != 0 && cfg.AllowAuto:
		return MODE_AUTO_AVOID, true
	}
	return 0, false
}

// updateLine 执行一个循迹 tick。看到线时按操作员速度档行驶；丢线搜索
// 窗口内油门减半，便于平缓找回；超过 LineLostMs 后由 LostLinePolicy
// 决定：SearchThenStop 停车、Continue 继续搜索、Stop 一丢线就停。
// 声呐舵机保持中位。
func updateLine(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	f := DriveFrame{SonarAngle: SONAR_CENTER_DEG}
	// 未武装或故障态下不推进循迹 PID 与丢线计时，避免静置时积分饱和或丢线窗口提前耗尽。
	if !st.Armed || st.Failsafe {
		if st.Line.Active {
			f.Flags |= FLAG_LINE_ACTIVE
		}
		st.PID.Reset()
		st.Line.LastError = 0
		st.Line.Lost = false
		st.Line.LostSinceMs = 0
		st.Line.HasLastMs = false
		return f
	}
	wasLost := st.Line.Lost
	err, active, lostMs := UpdateLine(&st.Line, in.Line, cfg.LineOrder, nowMs)
	if active {
		f.Flags |= FLAG_LINE_ACTIVE
	}
	// 丢线入场（实测→±300）或重捕回线（±300→实测）均存在阶跃跳变，清掉微分基线避免大 Kd 反向猛甩。
	if active == wasLost {
		st.PID.ClearDerivative()
	}

	// 丢线时先判断是否应该停车：Stop 策略立即停；其余策略在超过搜索
	// 窗口后停车，只有 Continue 永不因丢线停车。
	if !active {
		stop := cfg.LostLinePolicy == LOST_LINE_STOP
		if !stop && lostMs > cfg.LineLostMs {
			stop = cfg.LostLinePolicy != LOST_LINE_CONTINUE
		}
		if stop {
			// 丢线停车时复位 PID 与时间基线，避免残留积分或过长 dt 在重新寻回黑线时造成反向猛甩。
			st.PID.Reset()
			st.Line.HasLastMs = false
			return f
		}
	}

	throttle := st.Level
	if !active {
		// 沿最后方向搜索时降速。
		throttle = st.Level / 2
	}

	dtMs := clampDtMs(nowMs, st.Line.LastMs, st.Line.HasLastMs)
	st.Line.LastMs = nowMs
	st.Line.HasLastMs = true

	turn := LineTurnDt(err, st.Level, dtMs, &st.PID)
	f.Throttle = Clamp100(int32(throttle))
	f.Turn = turn
	f.Steering = turn
	f.Left, f.Right = mixWheels(cfg.Chassis, f.Throttle, f.Turn)
	return f
}

// updateAuto 执行一个自动避障 tick。FSM 直接接收当前武装状态（未武装时
// 复位）以及操作员速度档作为巡航油门；本函数只上报 FSM 要求的结果。
func updateAuto(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	// 将运行时热调后的航向保持 PI 与死区覆盖到本拍配置副本中（不改全局 cfg；HeadingHoldKd 保持 cfg 原值）。
	runCfg := cfg
	runCfg.HeadingHoldKp = st.HeadingKp
	runCfg.HeadingHoldKi = st.HeadingKi
	runCfg.HeadingHoldDeadbandCentiDeg = st.HeadingDeadband
	out := UpdateAvoid(&st.Avoid, AvoidInput{
		NowMs:          nowMs,
		DistMM:         in.SonarMM,
		DistValid:      in.SonarValid,
		IRLeft:         in.IRLeft,
		IRRight:        in.IRRight,
		YawCentiDeg:    in.YawCentiDeg,
		IMUOK:          in.IMUOK,
		Armed:          st.Armed && !st.Failsafe,
		CruiseThrottle: st.Level,
		Config:         runCfg,
	})

	f := DriveFrame{
		Throttle:   out.Throttle,
		Turn:       out.Turn,
		Left:       out.Left,
		Right:      out.Right,
		Steering:   out.Steering,
		SonarAngle: out.SonarAngle,
	}
	if out.Avoiding {
		f.Flags |= FLAG_AVOIDING
	}
	if out.Brake {
		f.Flags |= FLAG_BRAKE
	}
	if obstacleDetected(in.IRLeft, in.IRRight, in.SonarValid, in.SonarMM, cfg.ObstacleDistThresholdMM) {
		f.Flags |= FLAG_OBSTACLE
	}
	return f
}

// stepLevel 把手动速度档夹在 [0,MaxLevel]。
func stepLevel(st *State, cfg Config, delta int16) {
	level := st.Level + delta
	if level > cfg.MaxLevel {
		level = cfg.MaxLevel
	}
	if level < 0 {
		level = 0
	}
	st.Level = level
}

// mixWheels 按底盘类型选择混控。未知底盘用阿克曼（内轮减速），两种方式中
// 更保守的一种。
func mixWheels(kind ChassisKind, throttle, turn int16) (left, right int16) {
	if kind == CHASSIS_ARCADE {
		return ArcadeMix(throttle, turn)
	}
	return AckermannMix(throttle, turn)
}

// obstacleDetected 返回是否存在前向障碍：任一前向 IR 见障碍，或声呐有效读数小于避障阈值。
func obstacleDetected(irLeft, irRight, distValid bool, distMM, thresholdMM int32) bool {
	return irLeft || irRight || (distValid && distMM >= 0 && distMM < thresholdMM)
}

// clampDtMs 计算距上次采样的步长（ms），未建立基线或非正时取默认 10ms，上限夹至 100ms。
func clampDtMs(nowMs, lastMs int64, hasLast bool) int32 {
	if hasLast {
		if d := nowMs - lastMs; d > 0 {
			if d > 100 {
				return 100
			}
			return int32(d)
		}
	}
	return 10
}
