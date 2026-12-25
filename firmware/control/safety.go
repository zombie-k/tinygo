// 安全状态机与最终执行器门控（FAILSAFE > READY > DISARMED）。
package control

const (
	PS2_FAIL_LIMIT          uint8  = 3
	SONAR_CENTER_DEG        int16  = 90
	DEFAULT_LINK_TIMEOUT_MS uint32 = 500
)

// UpdateSafety 推进单拍安全状态机（全部时间戳为 uint32 ms，无符号差值回绕安全）。
func UpdateSafety(st *State, in *Inputs, cfg *Config, nowMs uint32) {
	if st.Mode == MODE_OFFBOARD {
		st.PS2OK = in.PS2.Present

		// 取 max(LinkStartMs, Host.LastDriveMs) 作为最近心跳基准（无符号回绕安全比较）。
		last := st.LinkStartMs
		if in.Host.HasDriveMs && int32(in.Host.LastDriveMs-last) > 0 {
			last = in.Host.LastDriveMs
		}
		timeout := cfg.LinkTimeoutMs
		if timeout == 0 {
			timeout = DEFAULT_LINK_TIMEOUT_MS
		}
		if nowMs-last > timeout {
			st.HostOK = false
			st.Armed = false
			st.Failsafe = true
			st.Reason = FAILSAFE_LINK_LOST
			st.Mode = MODE_RC
			st.LinkStartMs = 0
			AbortManeuver(st)
			resetControllers(st)
			return
		}
		st.HostOK = true
		return
	}

	if !in.PS2.Attempted {
		return
	}

	if in.PS2.Present {
		st.PS2EverConnected = true
		st.PS2OK = true
		st.PS2FailCount = 0
		if st.Failsafe && st.Reason == FAILSAFE_PS2_LOST {
			st.Failsafe = false
			st.Reason = FAILSAFE_NONE
		}
		return
	}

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

// Arm 统一显式武装原语：清故障锁存、置 Armed、复位速度环内部锁。
func Arm(st *State) {
	st.Armed = true
	st.Failsafe = false
	st.Reason = FAILSAFE_NONE
	st.Speed.Reset()
	st.OffboardObstacleLatched = false
}

// Disarm 有序解除武装原语：清 Armed、取消机动并复位速度环，不触发 Failsafe。
func Disarm(st *State) {
	st.Armed = false
	CancelManeuver(st)
	st.Speed.Reset()
	st.OffboardObstacleLatched = false
}

// Stop 最高优先级急停原语：撤防、锁存 FAILSAFE_DISARMED、中止在途机动并恢复原转向策略。
func Stop(st *State, nowMs uint32) {
	st.Armed = false
	st.Failsafe = true
	st.Reason = FAILSAFE_DISARMED
	AbortManeuver(st)
	st.Speed.Reset()
	st.Line.LastError = 0
	st.OffboardObstacleLatched = false
	if st.Mode == MODE_OFFBOARD {
		st.LinkStartMs = nowMs
		st.HostOK = true
	}
}

// SetMode 切换运行模式并执行安全复位。
func SetMode(st *State, cfg *Config, mode Mode, nowMs uint32) {
	setModeCaps(st, cfg.Caps, mode, nowMs)
}

func setModeCaps(st *State, caps Caps, mode Mode, nowMs uint32) {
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
	CancelManeuver(st)
	resetControllers(st)

	switch {
	case enteringLink:
		st.PS2FailCount = 0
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
	ResetAvoid(&st.Avoid)
	st.Speed.Reset()
	st.OffboardObstacleLatched = false
}

// HostAllows 判断上位机是否具备执行该权限级别命令的资格。
func HostAllows(st *State, p HostPermission) bool {
	switch p {
	case PERM_READ, PERM_STOP:
		return true
	case PERM_DRIVE:
		return st.Mode == MODE_OFFBOARD
	default:
		return false
	}
}

// ApplySafety 是最终执行器门控：未武装或有锁存故障时清零全部运动输出并将声呐回中。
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
