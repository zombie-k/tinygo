// 本文件是安全状态机与最终执行器门控。
// 安全优先级：FAILSAFE（锁存故障）> READY（Armed 且无故障）> DISARMED。
// PS2 连续 3 次读取失败（≈150ms，按 50ms 读取节拍）锁存 PS2Lost；
// Link 超过 LinkTimeoutMs（默认 500ms）没有驾驶命令锁存 LinkLost 并退回
// Manual；Stop 锁存 FailsafeDisarmed。锁存只能显式清除：START/SetReady(true)
// 清除并武装，进入 Link 清除但不武装，PS2 恢复只清 PS2Lost。
package control

const (
	// ps2FailLimit 是判定“已工作过的接收机掉线”所需的连续失败次数
	// （50ms 读取节拍下约 150ms）。
	ps2FailLimit = 3
	// sonarCenterDeg 是声呐舵机安全回中的角度（正前方 90°）。
	sonarCenterDeg int16 = 90
)

// UpdateSafety 推进一个 tick 的安全状态机。
//
// Link 模式完全忽略 PS2：上位机是唯一控制源，允许无手柄驾驶。链路丢失判据
// 是 nowMs 减去 max(最近驾驶命令时间, 进入 Link 时间) 超过 LinkTimeoutMs
// （<=0 表示关闭超时判定）；超时后 disarm、锁存 LinkLost、退回 Manual 并
// 清空各模式控制器，方便重新进入时从干净状态开始。
//
// 非 Link 模式只统计真正尝试过的 PS2 读取。成功读取会清零失败计数、只清除
// PS2Lost 这一种锁存（从不自动重新武装），并标记“曾经连接过”。曾经连上过
// 的接收机连续 3 次失败会锁存 FailsafePS2Lost；StopOnLinkLoss（默认）同时
// disarm。从未读到帧的接收机视为“未连接”，上电时不构成故障。
func UpdateSafety(st *State, in Inputs, cfg Config, nowMs int64) {
	if st.Mode == ModeLink {
		last := in.Host.LastDriveMs
		// 进入 Link 的时刻也算一次“心跳”，否则刚进入就可能立刻超时。
		if st.LinkStartMs > last {
			last = st.LinkStartMs
		}
		if cfg.LinkTimeoutMs > 0 && nowMs-last > cfg.LinkTimeoutMs {
			st.HostOK = false
			st.Armed = false
			st.Failsafe = true
			st.Reason = FailsafeLinkLost
			// 上位机已失去控制权：退出 Link 并复位各模式控制器，
			// 使重新进入 Link 时从干净状态开始。
			st.Mode = ModeManual
			st.LinkStartMs = 0
			st.PID.Reset()
			st.Line = LineState{}
			st.Avoid = AvoidState{}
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
		if st.Failsafe && st.Reason == FailsafePS2Lost {
			st.Failsafe = false
			st.Reason = FailsafeNone
		}
		return
	}

	// 计数封顶，避免长时间掉线后 uint8 回绕。
	if st.PS2FailCount < ps2FailLimit {
		st.PS2FailCount++
	}
	if st.PS2EverConnected && st.PS2FailCount >= ps2FailLimit {
		st.PS2OK = false
		st.Failsafe = true
		st.Reason = FailsafePS2Lost
		if cfg.StopOnLinkLoss {
			st.Armed = false
		}
	}
}

// Stop 是急停原语：总是 disarm 并锁存 FailsafeDisarmed，且不改模式，因此
// Link 中的上位机 Stop 仍保持链路，并重启链路丢失计时，给主机时间重新武装。
// 非 Link 的武装路径是 PS2 START；Link 的武装路径是主机 SetReady(true)
// （Link 中 START 被忽略）。PS2 SELECT 在本函数之后还会 SetMode(Manual)，
// 退出 Link 后回到非 Link 的 START 路径。
func Stop(st *State, nowMs int64) {
	st.Armed = false
	st.Failsafe = true
	st.Reason = FailsafeDisarmed
	if st.Mode == ModeLink {
		st.LinkStartMs = nowMs
		st.HostOK = true
	}
}

// SetMode 切换运行模式，并执行所有切换共有的安全复位：disarm、清空循迹
// PID 历史、复位循迹/避障记忆。非法模式或该车不支持的模式回退到 Manual。
// 进入 Link 会清除所有锁存故障并开始链路宽限窗口，但仍保持 disarm，直到
// 上位机发送 SetReady(true)。离开 Link 总是保持 disarm 并清 HostOK。
func SetMode(st *State, cfg Config, mode Mode, nowMs int64) {
	if mode > ModeLink ||
		(mode == ModeAuto && !cfg.AllowAuto) ||
		(mode == ModeLink && !cfg.AllowLink) {
		mode = ModeManual
	}

	wasLink := st.Mode == ModeLink
	enteringLink := mode == ModeLink

	st.Mode = mode
	st.Armed = false
	st.PID.Reset()
	st.Line = LineState{}
	st.Avoid = AvoidState{}

	switch {
	case enteringLink:
		st.PS2FailCount = 0
		st.Failsafe = false
		st.Reason = FailsafeNone
		st.LinkStartMs = nowMs
		st.HostOK = true
	case wasLink:
		st.HostOK = false
		st.LinkStartMs = 0
	}
}

// HostAllows 判断上位机能否执行某权限级别的命令（设计 §10.4）。
// 读取与停车总是允许；调参/执行器测试只在未武装或 Link 模式下允许；
// 驾驶只允许在 Link 模式，且命令处理器还要求车辆已武装。
func HostAllows(st *State, p HostPermission) bool {
	switch p {
	case PermRead, PermStop:
		return true
	case PermTune:
		return !st.Armed || st.Mode == ModeLink
	case PermDrive:
		return st.Mode == ModeLink
	default:
		return false
	}
}

// ApplySafety 是最终执行器门控。只有已武装且无锁存故障时原样放行；否则
// 清零全部运动输出（油门、转向、轮速、舵机转向）并把声呐舵机送回中位。
// Mode 与 Flags 保留，便于显示本 tick 实际所处的模式。
func ApplySafety(st *State, f DriveFrame) DriveFrame {
	if st.Armed && !st.Failsafe {
		return f
	}
	f.Throttle = 0
	f.Turn = 0
	f.Left = 0
	f.Right = 0
	f.Steering = 0
	f.SonarAngle = sonarCenterDeg
	return f
}
