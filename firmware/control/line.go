// 五路红外循迹误差计算、丢线计时与转向输出（纯 32 位整数，uint32 毫秒时间戳）。
package control

var lineWeights = [5]int32{-200, -100, 0, 100, 200}

const LOST_LINE_ERROR int32 = 300

func lineSensorActive(pins [5]bool) bool {
	for _, on := range pins {
		if on {
			return true
		}
	}
	return false
}

// LineError 计算五路逻辑有效采样（true=压黑线）的加权平均误差（正=线在右）与有效路数。
func LineError(pins [5]bool, order LineOrder) (err int32, active int) {
	var sum, count int32
	for i := range pins {
		if !pins[i] {
			continue
		}
		w := lineWeights[i]
		if order == LINE_TRACKING1_RIGHTMOST {
			w = -w
		}
		sum += w
		count++
	}
	if count == 0 {
		return 0, 0
	}
	return sum / count, int(count)
}

// UpdateLine 推进一拍循迹状态，返回当前误差、是否见线及累计丢线时长（uint32 ms）。
func UpdateLine(st *LineState, pins [5]bool, order LineOrder, nowMs uint32) (err int32, active bool, lostMs uint32) {
	e, n := LineError(pins, order)
	if n > 0 {
		st.LastError = e
		st.Lost = false
		st.LostSinceMs = 0
		st.Active = true
		return e, true, 0
	}

	if !st.Lost {
		st.Lost = true
		st.LostSinceMs = nowMs
	}
	st.Active = false

	switch {
	case st.LastError > 0:
		e = LOST_LINE_ERROR
	case st.LastError < 0:
		e = -LOST_LINE_ERROR
	default:
		e = 0
	}
	return e, false, nowMs - st.LostSinceMs
}

// LineTurn 以标称 10ms 步长计算循迹转向命令 [-100, 100]。
func LineTurn(err int32, level int16, pid *PID) int16 {
	return LineTurnDt(err, level, 10, pid)
}

// LineTurnDt 按实测步长 dtMs 计算循迹转向命令，转向权限随速度档线性放宽（夹紧 [30, 100]）。
func LineTurnDt(err int32, level int16, dtMs int32, pid *PID) int16 {
	raw := pid.ComputeErrorDt(err, dtMs) / 1000
	maxTurn := int32(level) * 2
	if maxTurn < 30 {
		maxTurn = 30
	} else if maxTurn > 100 {
		maxTurn = 100
	}
	if raw > maxTurn {
		raw = maxTurn
	} else if raw < -maxTurn {
		raw = -maxTurn
	}
	return int16(raw)
}
