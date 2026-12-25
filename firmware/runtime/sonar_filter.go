// Package runtime 是双车 STM32 固件的统一单协程非阻塞实时运行时：
//   - 单主循环直抽 USART1 中断 RX 环（取消第 2 协程，直省 4KB SRAM）；
//   - 128B 非阻塞 USART1 TX DMA 环（单拍入环 <20 µs，零忙等）；
//   - 20ms MPU 2B 突发读后立刻发起 1 页 129B OLED DMA（2.9ms ≪ 19ms 窗口，彻底消除总线饥饿）；
//   - 严格单拍正序：采样 -> 排空 UART 与预动作 -> 控制步进 -> 统一写执行器 -> 遥测入环/OLED/PS2 -> IWDG 喂狗。
package runtime

// SonarFilter 是 3 点中值滤波器（纯 Go、uint32 毫秒时钟、零堆分配），
// 滤除 HC-SR04 单次杂波回波，超有效窗返回无效 (-1, false)。
type SonarFilter struct {
	buf      [3]int32
	count    uint8
	idx      uint8
	lastMM   int32
	lastMs   uint32
	hasValid bool
	MaxGapMs uint32 // 超过该间隔无回波则清空历史缓冲（0 默认 300ms）
}

// Push 记录一次有效回波（mm >= 0）与时间戳 nowMs（uint32 ms），更新中值输出。
func (f *SonarFilter) Push(mm int32, nowMs uint32) {
	if mm < 0 {
		return
	}
	maxGap := f.MaxGapMs
	if maxGap == 0 {
		maxGap = 300
	}
	if f.hasValid && nowMs-f.lastMs > maxGap {
		f.count = 0
		f.idx = 0
	}
	f.buf[f.idx] = mm
	f.idx++
	if f.idx >= 3 {
		f.idx = 0
	}
	if f.count < 3 {
		f.count++
	}
	f.lastMM = median3(f.buf, f.count)
	f.lastMs = nowMs
	f.hasValid = true
}

// Reset 清空历史样本（舵机跨角扫描时调用），保留 MaxGapMs 配置。
func (f *SonarFilter) Reset() {
	gap := f.MaxGapMs
	*f = SonarFilter{MaxGapMs: gap}
}

// Reading 返回滤波距离与有效标志；无有效数据或超过 validWindowMs 返回 (-1, false)。
func (f *SonarFilter) Reading(nowMs, validWindowMs uint32) (int32, bool) {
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
