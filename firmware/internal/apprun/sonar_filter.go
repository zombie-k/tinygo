package apprun

// SonarFilter 是 3 点中值滤波器，用于滤除 HC-SR04 超声波单次杂波回波，
// 同时保持有效窗语义（超窗即返回无效 -1）。纯逻辑实现，无堆分配。
type SonarFilter struct {
	buf      [3]int32
	count    uint8
	idx      uint8
	lastMM   int32
	lastMs   int64
	hasValid bool
}

// Push 记录一次有效回波（mm >= 0）与时间戳 nowMs，并更新中值输出。
// 负值被忽略。
func (f *SonarFilter) Push(mm int32, nowMs int64) {
	if mm < 0 {
		return
	}
	f.buf[f.idx] = mm
	f.idx = (f.idx + 1) % 3
	if f.count < 3 {
		f.count++
	}
	f.lastMM = median3(f.buf, f.count)
	f.lastMs = nowMs
	f.hasValid = true
}

// Reset 清空历史样本（例如舵机切换扫描角度时可避免旧角度样本残留）。
func (f *SonarFilter) Reset() {
	*f = SonarFilter{}
}

// Reading 返回当前滤波后的距离与是否仍在 validWindowMs 有效窗内。
// 无效或超窗时返回 (-1, false)。
func (f *SonarFilter) Reading(nowMs, validWindowMs int64) (int32, bool) {
	if !f.hasValid || nowMs-f.lastMs > validWindowMs {
		return -1, false
	}
	return f.lastMM, true
}

func median3(buf [3]int32, count uint8) int32 {
	switch count {
	case 0:
		return -1
	case 1:
		return buf[0]
	case 2:
		return (buf[0] + buf[1]) / 2
	default:
		a, b, c := buf[0], buf[1], buf[2]
		if a > b {
			a, b = b, a
		}
		if b > c {
			b, c = c, b
		}
		if a > b {
			a, b = b, a
		}
		return b
	}
}
