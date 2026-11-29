// 五路循迹误差与丢线计时。
package control

// 本文件把五路循迹采样转成转向误差，并维护丢线记忆。
// 误差量纲与转向一致：正=线在右；单路权重 [-200,-100,0,100,200]；
// 丢线时保持上次误差符号并用 ±300 继续朝该方向搜索。
// 输入 pins 已是逻辑有效（true=压线），低有效取反由应用层采样时完成。

// lineWeights 把传感器下标 0..4（左到右）映射为误差权重；
// 正值表示线在右侧。Tracking1 在最右时由 LineError 整体取反。
var lineWeights = [5]int32{-200, -100, 0, 100, 200}

// LOST_LINE_ERROR 是丢线后继续搜索时的误差幅值，方向沿用上次有效误差的符号。
const LOST_LINE_ERROR int32 = 300

// lineSensorActive 报告五路采样中是否有任一路看到线。用于与模式无关地
// 刷新 LineState.Active（状态/遥测的在线位）。
func lineSensorActive(pins [5]bool) bool {
	for _, on := range pins {
		if on {
			return true
		}
	}
	return false
}

// LineError 把五路采样转换成循迹误差。pins[i] 为 true 表示第 i 路看到线
// （低有效取反在应用层采样时完成），因此这里不做任何取反。多路同时有效时
// 取权重平均；同时返回有效路数，便于区分“线在中间”（err 0, active 1）与
// “完全丢线”（active 0）。
func LineError(pins [5]bool, order LineOrder) (err int32, active int) {
	var sum int32
	var count int32
	for i := range pins {
		if !pins[i] {
			continue
		}
		w := lineWeights[i]
		// 传感器顺序镜像时权重取反，保持正误差始终表示线在右侧。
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

// UpdateLine 用一帧采样更新循迹器记忆。看到线时返回实测误差并清除丢线
// 状态；丢线后保持上次误差的符号，向外扩大为 ±LOST_LINE_ERROR 继续搜索，
// 同时返回已丢线时长（ms），供调用方应用 LostLinePolicy。
// 上次误差恰为 0 时没有方向信息，丢线误差保持 0。
func UpdateLine(st *LineState, pins [5]bool, order LineOrder, nowMs int64) (err int32, active bool, lostMs int64) {
	e, n := LineError(pins, order)
	if n > 0 {
		st.LastError = e
		st.Lost = false
		st.LostSinceMs = 0
		st.Active = true
		return e, true, 0
	}

	// 只记录第一次丢线的时刻，后续 tick 保持同一计时起点。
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

	lost := nowMs - st.LostSinceMs
	// 时间戳回绕或乱序时不让负的丢线时长传播出去。
	if lost < 0 {
		lost = 0
	}
	return e, false, lost
}

// 本文件把循迹误差转成转向命令：PID 输出先除回 1000，
// 再按速度档限制转向权限：上限 = clamp(level*2, 30, 100)。
// level 越高转弯权限越大，但下限 30 保证慢速也能回线。

// LineTurn 将循迹误差转为转向命令 [-100,100]（默认标称 10ms 周期）。
// PID 输出按 ×1000 约定计算后除以 1000；转向权限随速度增长（level*2），
// 但被限制在 [30,100]，最后把输出夹到 ±maxTurn。两车算法一致，无需 cfg。
func LineTurn(err int32, level int16, pid *PID) int16 {
	return LineTurnDt(err, level, 10, pid)
}

// LineTurnDt 按实际控制步长 dtMs（标称 10ms，内部夹紧在 [5,100]ms）计算循迹转向命令，
// 避免偶发超拍时 PID 积分/微分等效增益漂移。
func LineTurnDt(err int32, level int16, dtMs int32, pid *PID) int16 {
	raw := pid.ComputeErrorDt(err, dtMs) / 1000

	maxTurn := int32(level) * 2
	if maxTurn < 30 {
		maxTurn = 30
	}
	if maxTurn > 100 {
		maxTurn = 100
	}

	if raw > maxTurn {
		raw = maxTurn
	} else if raw < -maxTurn {
		raw = -maxTurn
	}
	return int16(raw)
}
