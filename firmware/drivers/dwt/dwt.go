package dwt

/*
STM32（以及大多数 Cortex-M3/M4 芯片）内部有一个调试单元叫做 DWT (Data Watchpoint and Trace)。它有一个寄存器 CYCCNT，每经过一个 CPU 时钟周期就会 +1。
开销：读取它只需要 1 条汇编指令，耗时 几纳秒。
精度：1 / 72,000,000 秒 (在 72MHz 主频下)。
内存：0 内存分配，就是一个单纯的 uint32 寄存器读取。
*/

/*
// --- Cortex-M DWT 寄存器定义 ---
const (
	DEM_CR     = 0xE000EDFC
	DWT_CTRL   = 0xE0001000
	DWT_CYCCNT = 0xE0001004
	DWT_LAR    = 0xE000FB00
)

const (
	US = 1
	MS = 1000 * US
)

var (
	enabled         bool
	cpuFreq         uint32 // CPU 主频 (Hz)
	cyclesPerMicros uint32 // 每微秒周期数 (缓存用于快速计算) // 72MHz 下，1us = 72 cycles

	regCycCnt = (*volatile.Register32)(unsafe.Pointer(uintptr(DWT_CYCCNT)))
	regCtrl   = (*volatile.Register32)(unsafe.Pointer(uintptr(DWT_CTRL)))
)

func Enable() bool {
	if enabled {
		return true
	}
	// 1. 软件解锁
	lar := (*uint32)(unsafe.Pointer(uintptr(DWT_LAR)))
	*lar = 0xC5ACCE55

	// 2. 开启调试时钟
	demcr := (*uint32)(unsafe.Pointer(uintptr(DEM_CR)))
	*demcr |= 0x0100000

	regCycCnt.Set(0)

	// 3. 开启周期计数
	//dwtCtrl := (*uint32)(unsafe.Pointer(uintptr(DWT_CTRL)))
	//*dwtCtrl |= 1
	currentCtrl := regCtrl.Get()
	regCtrl.Set(currentCtrl | 1)

	for retry := 0; retry < 5; retry++ {
		// 4. 自检
		start := Get()
		for i := 0; i < 10000; i++ {
			arm.Asm("nop")
		}
		end := Get()
		if start != end {
			enabled = true
			cpuFreq = machine.CPUFrequency()

			// 缓存微秒系数 (兼容旧代码)
			cyclesPerMicros = cpuFreq / 1000000
			if cyclesPerMicros == 0 {
				cyclesPerMicros = 72
			}
			return true
		}
		// 如果没动，尝试“踢”一下：先关再开
		regCtrl.Set(currentCtrl &^ 1) // 关
		arm.Asm("nop")
		regCtrl.Set(currentCtrl | 1) // 开
	}
	return false
}

// Get 获取当前 CPU 周期数 (1 tick ≈ 13.8ns @ 72MHz)
func Get() uint32 {
	return regCycCnt.Get()
}

func IsEnabled() bool {
	return enabled
}

// CyclesToNanos 将周期数转换为纳秒
// 公式: ns = cycles * 1,000,000,000 / Freq
func CyclesToNanos(cycles uint32) uint32 {
	if cpuFreq == 0 {
		return 0
	}
	// 使用 uint64 防止乘法溢出
	return uint32((uint64(cycles) * 1_000_000_000) / uint64(cpuFreq))
}

// NanosToCycles 将纳秒转换为周期数
// 公式: cycles = ns * Freq / 1,000,000,000
func NanosToCycles(nanos uint32) uint32 {
	return uint32((uint64(nanos) * uint64(cpuFreq)) / 1_000_000_000)
}

// DelayNs 纳秒级延时
func DelayNs(ns uint32) {
	if !Enable() {
		return
	}
	start := Get()
	target := NanosToCycles(ns)
	for Get()-start < target {
		arm.Asm("nop")
	}
}

func MicrosToCycles(us uint32) uint32 {
	return us * cyclesPerMicros
}

func CyclesToMicros(cycles uint32) uint32 {
	if cyclesPerMicros == 0 {
		return 0
	}
	return cycles / cyclesPerMicros
}

func DelayUs(us uint32) {
	if !Enable() {
		return
	}
	start := Get()
	target := us * cyclesPerMicros
	for Get()-start < target {
		arm.Asm("nop")
	}
}

type Ticker struct {
	next   uint32
	period uint32
}

func NewTicker(intervalUs uint32) *Ticker {
	now := Get()
	cycles := MicrosToCycles(intervalUs)
	return &Ticker{next: now, period: cycles}
}

func (t *Ticker) Tick() bool {
	if !enabled {
		return false
	}
	now := Get()
	if int32(now-t.next) >= 0 {
		t.next += t.period
		//t.next = now + t.period
		return true
	}
	return false
}

func (t *Ticker) Tick2(now uint32) bool {
	if !enabled {
		return false
	}
	if int32(now-t.next) >= 0 {
		t.next += t.period
		//t.next = now + t.period
		return true
	}
	return false
}

// Remaining 返回距离下一次触发还剩多少周期
// 如果已经过期，返回 0
func (t *Ticker) Remaining() uint32 {
	if !enabled {
		return 0
	}
	now := Get()

	diff := t.next - now
	// 如果 diff > 2^31 (即转为 int32 是负数)，说明 now 已经超过 next 了 (过期)
	// 或者正好等于 0
	if int32(diff) <= 0 {
		return 0
	}
	return diff
}

func (t *Ticker) RemainingWithCycles(now uint32) uint32 {
	if !enabled {
		return 0
	}
	diff := t.next - now
	if int32(diff) <= 0 {
		return 0
	}
	return diff
}


*/
