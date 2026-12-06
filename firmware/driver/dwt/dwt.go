package dwt

import (
	"device/arm"
	"machine"
	"runtime/volatile"
	"unsafe"
)

/*
STM32（以及大多数 Cortex-M3/M4 芯片）内部有一个调试单元叫做 DWT (Data Watchpoint and Trace)。它有一个寄存器 CYCCNT，每经过一个 CPU 时钟周期就会 +1。
开销：读取它只需要 1 条汇编指令，耗时 几纳秒。
精度：1 / 72,000,000 秒 (在 72MHz 主频下)。
内存：0 内存分配，就是一个单纯的 uint32 寄存器读取。
*/

// --- Cortex-M DWT 寄存器定义 ---
const (
	DEM_CR     = 0xE000EDFC // DEMCR
	DWT_CTRL   = 0xE0001000
	DWT_CYCCNT = 0xE0001004
	// CoreSight LAR：DWT base 0xE0001000 + 0xFB0。带软件锁的核（部分 M4/M7）
	// 需写 0xC5ACCE55；Cortex-M3/F103 无此锁，写此处多为 RAZ/WI。
	DWT_LAR = 0xE0001FB0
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

	// --- 阶段 1: 环境准备 ---
	// 开启 TRCENA (DEBUG Exception and Monitor Control Register)
	// 这是访问 DWT 的“总开关”，冷启动时必须手动置位
	demcr := (*volatile.Register32)(unsafe.Pointer(uintptr(DEM_CR)))
	demcr.Set(demcr.Get() | (1 << 24))
	memoryBarrier()

	// 2. 软件解锁 DWT（有 LAR 的核需要；F103 上无害）
	writeRegister(uintptr(DWT_LAR), 0xC5ACCE55)

	// --- 阶段 2: 强制重置状态机 ---
	// 先彻底关闭 DWT 计数器，防止冷启动时处于中间态
	regCtrl.Set(0) // Disable CYCCNT
	memoryBarrier()

	// 清零计数器
	regCycCnt.Set(0)
	memoryBarrier()

	// 重新开启计数器 (CYCCNTENA)
	regCtrl.Set(1)
	memoryBarrier()

	// --- 阶段 3: 循环自检 ---
	// 冷启动时，时钟切换（HSI->HSE->PLL）可能正在进行，通过增加重试次数覆盖这段波动期
	for retry := 0; retry < 10; retry++ {
		start := regCycCnt.Get()
		// 稍微拉长一点等待时间，确保时钟慢速时也能检测到变化
		for i := 0; i < 5000; i++ {
			arm.Asm("nop")
		}
		end := regCycCnt.Get()

		// != 而非 >：重试路径不清零时，CYCCNT 回绕仍能判活
		if end != start {
			enabled = true
			// 重新获取频率，防止冷启动时 RCC 还没切到 72MHz 的旧值
			cpuFreq = machine.CPUFrequency()
			if cpuFreq == 0 {
				cpuFreq = 72000000 // 默认保底
			}
			cyclesPerMicros = cpuFreq / 1_000_000
			if cyclesPerMicros == 0 {
				cyclesPerMicros = 72
			}
			return true
		}

		// 如果失败，尝试抖动（Toggle）控制位
		regCtrl.Set(0)
		arm.Asm("nop")
		regCtrl.Set(1)
		memoryBarrier()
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

// CyclesToNanos 将周期数转换为纳秒（饱和到 uint32 上限，防止 >4.29s 时静默回绕为极短时间）
// 公式: ns = cycles * 1,000,000,000 / Freq
func CyclesToNanos(cycles uint32) uint32 {
	if cpuFreq == 0 {
		return 0
	}
	// 使用 uint64 防止乘法溢出，并饱和保护防止回绕
	v := (uint64(cycles) * 1_000_000_000) / uint64(cpuFreq)
	if v > 0xffff_ffff {
		return 0xffff_ffff
	}
	return uint32(v)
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
	v := uint64(us) * uint64(cyclesPerMicros)
	// 上限夹在 0x7fff_ffff，避免 DelayUs 中 Get()-start 越过 0xffff_ffff 后死循环
	if v > 0x7fff_ffff {
		return 0x7fff_ffff
	}
	return uint32(v)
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
	target := MicrosToCycles(us)
	for Get()-start < target {
		arm.Asm("nop")
	}
}

type Ticker struct {
	next   uint32
	period uint32
}

// NewTicker 创建周期触发器。首次 Tick 在 intervalUs 之后（非立即触发）。
// 调用前应先 Enable；未使能时 period 可能为 0，Tick 会一直返回 false。
func NewTicker(intervalUs uint32) *Ticker {
	now := Get()
	cycles := MicrosToCycles(intervalUs)
	return &Ticker{next: now + cycles, period: cycles}
}

func (t *Ticker) Tick() bool {
	if !enabled || t.period == 0 {
		return false
	}
	now := Get()
	if int32(now-t.next) >= 0 {
		t.next += t.period
		return true
	}
	return false
}

func (t *Ticker) Tick2(now uint32) bool {
	if !enabled || t.period == 0 {
		return false
	}
	if int32(now-t.next) >= 0 {
		t.next += t.period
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

// memoryBarrier 内存屏障，确保指令执行顺序
// 在修改控制寄存器（如 DEMCR, LAR）后必须调用
func memoryBarrier() {
	arm.Asm("dsb") // Data Synchronization Barrier: 确保数据写入完成
	arm.Asm("isb") // Instruction Synchronization Barrier: 清空流水线，确保后续指令读取最新状态
}

// writeRegister 封装 volatile 写入，减少代码冗余
func writeRegister(addr uintptr, value uint32) {
	reg := (*volatile.Register32)(unsafe.Pointer(addr))
	reg.Set(value)
	memoryBarrier()
}
