// 武装/失联/急停与输出门控。
package control

// 本文件是安全状态机与最终执行器门控。
// 安全优先级：FAILSAFE（锁存故障）> READY（Armed 且无故障）> DISARMED。
// PS2 连续 3 次读取失败（≈150ms，按 50ms 读取节拍）锁存 PS2Lost；
// Link 超过 LinkTimeoutMs（配置 <=0 时用默认 500ms）没有驾驶命令锁存
// LinkLost 并退回 RC；Stop 锁存 FAILSAFE_DISARMED。锁存只能显式清除：
// START/SetReady(true) 清除并武装，进入 Offboard 只清 PS2Lost 但不武装，
// PS2 恢复只清 PS2Lost。

const (
	// PS2_FAIL_LIMIT 是判定“已工作过的接收机掉线”所需的连续失败次数
	// （50ms 读取节拍下约 150ms）。
	PS2_FAIL_LIMIT = 3
	// SONAR_CENTER_DEG 是声呐舵机安全回中的角度（正前方 90°）。
	SONAR_CENTER_DEG int16 = 90
	// DEFAULT_LINK_TIMEOUT_MS 是 cfg.LinkTimeoutMs<=0 时使用的链路超时，
	// 防止误配置把超时判定关成 fail-open。
	DEFAULT_LINK_TIMEOUT_MS int64 = 500
)

// UpdateSafety 推进一个 tick 的安全状态机。
//
// Offboard 模式完全忽略 PS2：上位机是唯一控制源，允许无手柄驾驶。链路丢失判据
// 是 nowMs 减去 max(最近驾驶命令时间, 进入 Offboard 时间) 超过 LinkTimeoutMs
// （<=0 时回退到 DEFAULT_LINK_TIMEOUT_MS=500，超时永不关闭）；超时后 disarm、
// 锁存 LinkLost、退回 RC 并清空各模式控制器，方便重新进入时从干净状态
// 开始。PS2 丢失在 Offboard 中只影响 PS2OK 在线位，不触发 failsafe。
//
// 非 Offboard 模式只统计真正尝试过的 PS2 读取。成功读取会清零失败计数、只清除
// PS2Lost 这一种锁存（从不自动重新武装），并标记“曾经连接过”。曾经连上过
// 的接收机连续 3 次失败会锁存 FAILSAFE_PS2_LOST；StopOnLinkLoss（默认）同时
// disarm。从未读到帧的接收机视为“未连接”，上电时不构成故障。
func UpdateSafety(st *State, in Inputs, cfg Config, nowMs int64) {
	if st.Mode == MODE_OFFBOARD {
		// PS2 在 Offboard 中不是控制源：只刷新在线位供状态/遥测显示，
		// 不累计失败次数、不触发 PS2Lost。
		st.PS2OK = in.PS2.Present

		last := in.Host.LastDriveMs
		// 进入 Offboard 的时刻也算一次“心跳”，否则刚进入就可能立刻超时。
		if st.LinkStartMs > last {
			last = st.LinkStartMs
		}
		timeout := cfg.LinkTimeoutMs
		if timeout <= 0 {
			timeout = DEFAULT_LINK_TIMEOUT_MS
		}
		if nowMs-last > timeout {
			st.HostOK = false
			st.Armed = false
			st.Failsafe = true
			st.Reason = FAILSAFE_LINK_LOST
			// 上位机已失去控制权：退出 Offboard 并复位各模式控制器，
			// 使重新进入 Offboard 时从干净状态开始。
			st.Mode = MODE_RC
			st.LinkStartMs = 0
			resetControllers(st)
			return
		}
		st.HostOK = true
		return
	}

	// 本 tick 没有尝试读取 PS2 时，无法判断在线状态，保持计数不变。
	if !in.PS2.Attempted {
		return
	}

	if in.PS2.Present {
		st.PS2EverConnected = true
		st.PS2OK = true
		st.PS2FailCount = 0
		// 只清除 PS2 掉线锁存；其他原因（Stop、协议错误等）必须保留。
		if st.Failsafe && st.Reason == FAILSAFE_PS2_LOST {
			st.Failsafe = false
			st.Reason = FAILSAFE_NONE
		}
		return
	}

	// 计数封顶，避免长时间掉线后 uint8 回绕。
	if st.PS2FailCount < PS2_FAIL_LIMIT {
		st.PS2FailCount++
	}
	if st.PS2EverConnected && st.PS2FailCount >= PS2_FAIL_LIMIT {
		st.PS2OK = false
		st.Failsafe = true
		st.Reason = FAILSAFE_PS2_LOST
		if cfg.StopOnLinkLoss {
			st.Armed = false
		}
	}
}

// Arm 是统一显式武装原语（PS2 START 与 Offboard SetReady(true) 共用）：
// 清除故障锁存、置位 Armed，并强制复位 SpeedState（释放堵转内部锁存，杜绝重武装首拍立刻二次触发 FAILSAFE_STALL）。
func Arm(st *State) {
	st.Armed = true
	st.Failsafe = false
	st.Reason = FAILSAFE_NONE
	st.Speed.Reset()
	st.OffboardObstacleLatched = false
}

// Disarm 是有序解除武装原语（PS2 START 撤防与 Offboard SetReady(false) 共用）：
// 清除 Armed 并复位 SpeedState 与避障滞回锁存，不触发 Failsafe 锁存。
func Disarm(st *State) {
	st.Armed = false
	st.Speed.Reset()
	st.OffboardObstacleLatched = false
}

// Stop 是急停原语：总是 disarm 并锁存 FAILSAFE_DISARMED，且不改模式，因此
// Offboard 中的上位机 Stop 仍保持链路，并重启链路丢失计时，给主机时间重新武装。
// 非 Offboard 的武装路径是 PS2 START；Link 的武装路径是主机 SetReady(true)
// （Offboard 中 START 被忽略）。PS2 SELECT 在本函数之后还会 SetMode(MODE_RC)，
// 退出 Offboard 后回到非 Offboard 的 START 路径。
func Stop(st *State, nowMs int64) {
	st.Armed = false
	st.Failsafe = true
	st.Reason = FAILSAFE_DISARMED
	// 停车立即清空速度环与循迹丢线方向记忆，保证下一次武装从干净状态开始。
	st.Speed.Reset()
	st.Line.LastError = 0
	st.OffboardObstacleLatched = false
	if st.Mode == MODE_OFFBOARD {
		st.LinkStartMs = nowMs
		st.HostOK = true
	}
}

// SetMode 切换运行模式，并执行所有切换共有的安全复位：disarm、清空循迹
// PID 历史、复位循迹/避障记忆。越界模式号（>MODE_OFFBOARD）回退 RC 并锁存
// FAILSAFE_MODE_CHANGE；合法但该车不支持的模式（缺少对应 CAP_* 能力位）
// 只回退 RC，不额外锁存。进入 Offboard 只清除 PS2Lost 并开始链路宽限窗口，
// Disarmed/LinkLost/Protocol 等锁存保留；进入 Offboard 仍保持 disarm，直到
// 上位机发送 SetReady(true)。离开 Link 总是保持 disarm 并清 HostOK。
func SetMode(st *State, cfg Config, mode Mode, nowMs int64) {
	setModeCaps(st, cfg.Caps, mode, nowMs)
}

func setModeCaps(st *State, caps Caps, mode Mode, nowMs int64) {
	invalid := mode > MODE_OFFBOARD
	if invalid ||
		(mode == MODE_AUTO_LINE && caps&CAP_LINE == 0) ||
		(mode == MODE_AUTO_AVOID && caps&CAP_AUTO_AVOID == 0) ||
		(mode == MODE_OFFBOARD && caps&CAP_OFFBOARD == 0) {
		mode = MODE_RC
	}

	wasLink := st.Mode == MODE_OFFBOARD
	enteringLink := mode == MODE_OFFBOARD

	st.Mode = mode
	st.Armed = false
	resetControllers(st)

	switch {
	case enteringLink:
		st.PS2FailCount = 0
		// 只清除 PS2 掉线锁存；Stop 的 Disarmed、链路超时的 LinkLost、
		// 协议错误都必须保留，进入 Offboard 不能成为清故障的旁路。
		if st.Failsafe && st.Reason == FAILSAFE_PS2_LOST {
			st.Failsafe = false
			st.Reason = FAILSAFE_NONE
		}
		st.LinkStartMs = nowMs
		st.HostOK = true
	case wasLink:
		st.HostOK = false
		st.LinkStartMs = 0
	}

	if invalid {
		st.Failsafe = true
		st.Reason = FAILSAFE_MODE_CHANGE
	}
}

func resetControllers(st *State) {
	st.PID.Reset()
	st.Line = LineState{}
	st.Avoid = AvoidState{}
	st.Speed.Reset()
	st.OffboardObstacleLatched = false
}

// HostAllows 判断上位机能否执行某权限级别的命令（设计 §10.4）。
// 读取与停车总是允许；调参/执行器测试只在未武装或 Offboard 模式下允许；
// 驾驶只允许在 Offboard 模式，且命令处理器还要求车辆已武装。
func HostAllows(st *State, p HostPermission) bool {
	switch p {
	case PERM_READ, PERM_STOP:
		return true
	case PERM_TUNE:
		return !st.Armed || st.Mode == MODE_OFFBOARD
	case PERM_DRIVE:
		return st.Mode == MODE_OFFBOARD
	default:
		return false
	}
}

// ApplySafety 是最终执行器门控。只有已武装且无锁存故障时原样放行；否则
// 清零全部运动输出（油门、转向、轮速目标、速度环 PWM、舵机转向）并把声呐
// 舵机送回中位。Mode 与 Flags 保留，便于显示本 tick 实际所处的模式，并让
// FLAG_STOPPED 等事件标志穿过门控到达应用层。
func ApplySafety(st *State, f DriveFrame) DriveFrame {
	if st.Armed && !st.Failsafe {
		return f
	}
	f.Throttle = 0
	f.Turn = 0
	f.Left = 0
	f.Right = 0
	f.PWML = 0
	f.PWMR = 0
	f.Steering = 0
	f.SonarAngle = SONAR_CENTER_DEG
	return f
}
