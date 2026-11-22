// Package dwt 使用 Cortex-M 内核的 DWT（Data Watchpoint and Trace）周期
// 计数器 CYCCNT 提供高精度、零堆分配的计时、忙等延时和周期 Ticker。
//
// # 为什么用 DWT
//
// DWT 是 ARM CoreSight 调试单元的一部分，CYCCNT 是其中每经过一个 CPU
// 时钟周期就自增 1 的 32 位计数器：72MHz 下分辨率约 13.9ns。读取它只是
// 对 0xE0001004 做一次 32 位 volatile 读，开销远低于通用定时器中断的
// 进入/退出，也不占用定时器资源；相比依赖时区/日历数据的方案（tzdata）
// 更是零依赖、零内存。非常适合裸机上的纳秒级忙等和软定时。
//
// 注意 CYCCNT 会在 2^32 个周期后回绕（72MHz 约 59.6 秒）。本包所有
// 时间比较都使用“无符号相减再按 int32 解释”的技巧：只要两次采样间隔
// 小于 2^31 个周期，差值就能得到正确符号，从而安全跨越回绕点。
//
// # 启动步骤（冷启动修正）
//
//  1. 置位 DEMCR.TRCENA（bit24），打开调试/跟踪总开关；
//  2. 向 DWT_LAR 写入解锁魔数 0xC5ACCE55（Cortex-M3 强制要求）；
//  3. 关闭 CYCCNT、清零，再置位 CYCCNTENA（bit0）重新使能；
//  4. 循环读取 CYCCNT 确认其递增。冷启动时 HSI->HSE->PLL 时钟切换
//     可能尚未完成，重试循环可覆盖这段波动期；成功后重新读取实际
//     CPU 频率，避免沿用切换前的旧频率。
//
// 每次修改 DEMCR、LAR、DWT_CTRL 等核心寄存器后都执行 DSB+ISB 内存
// 屏障，保证写入真正到达硬件、后续指令读到最新状态，否则可能出现
// “已写但未生效”或读到旧值的问题。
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
	DemCr     = 0xE000EDFC // Debug Exception and Monitor Control Register（TRCENA 在此）
	DwtCtrl   = 0xE0001000 // DWT Control Register（bit0 = CYCCNTENA）
	DwtCycCnt = 0xE0001004 // DWT Cycle Count Register，每个 CPU 周期 +1
	DwtLar    = 0xE000FB00 // DWT Lock Access Register，写入解锁魔数才能配置
)

// 时间单位换算常量（微秒制）。
const (
	US = 1
	MS = 1000 * US
)

// 模块级状态：enabled 一经成功置位便不再下降；频率缓存避免每次换算
// 都调用 machine.CPUFrequency()。
var (
	enabled         bool
	cpuFreq         uint32 // CPU 主频 (Hz)
	cyclesPerMicros uint32 // 每微秒周期数 (缓存用于快速计算) // 72MHz 下，1us = 72 cycles

	regCycCnt = (*volatile.Register32)(unsafe.Pointer(uintptr(DwtCycCnt)))
	regCtrl   = (*volatile.Register32)(unsafe.Pointer(uintptr(DwtCtrl)))
)

// Enable 初始化并使能 DWT 周期计数器，成功返回 true；已使能时直接返回。
//
// 冷启动时外设/时钟可能处于中间态，因此依次执行：打开 TRCENA ->
// 解锁 LAR -> 复位并重新使能 CYCCNT -> 自检计数是否递增。自检最多
// 重试 10 次，失败时抖动 CYCCNTENA 控制位（关-开），给时钟切换留出时间。
func Enable() bool {
	if enabled {
		return true
	}

	// --- 阶段 1: 环境准备 ---
	// 开启 TRCENA (Debug Exception and Monitor Control Register)
	// 这是访问 DWT 的“总开关”，冷启动时必须手动置位
	demcr := (*volatile.Register32)(unsafe.Pointer(uintptr(DemCr)))
	demcr.Set(demcr.Get() | (1 << 24))
	memoryBarrier()

	// 2. 软件解锁 DWT (Cortex-M3 强制要求)
	writeRegister(uintptr(DwtLar), 0xC5ACCE55)

	// --- 阶段 2: 强制重置状态机 ---
	// 先彻底关闭 DWT 计数器，防止冷启动时处于中间态
	regCtrl.Set(0) // Disable CYCCNT
	memoryBarrier()

	// 清零计数器
	regCycCnt.Set(0)
	memoryBarrier()

	// 重新开启计数器 (CYCCNTENA)
	// 写 1 只置 bit0，其余控制位保持默认（不产生中断、不暂停）。
	regCtrl.Set(1)
	memoryBarrier()

	// --- 阶段 3: 循环自检 ---
	// 冷启动时，时钟切换（HSI->HSE->PLL）可能正在进行，通过增加重试次数覆盖这段波动期
	for retry := 0; retry < 10; retry++ {
		start := regCycCnt.Get()
		// 稍微拉长一点等待时间，确保时钟慢速时也能检测到变化
		// （HSI 8MHz 时 5000 个 NOP 也足以让 CYCCNT 走过若干周期）
		for i := 0; i < 5000; i++ {
			arm.Asm("nop")
		}
		end := regCycCnt.Get()

		if end > start {
			enabled = true
			// 重新获取频率，防止冷启动时 RCC 还没切到 72MHz 的旧值
			cpuFreq = machine.CPUFrequency()
			if cpuFreq == 0 {
				cpuFreq = 72000000 // 默认保底
			}
			// 缓存“每微秒周期数”，后续换算只做一次除法。
			cyclesPerMicros = cpuFreq / 1000000
			return true
		}

		// 如果失败，尝试抖动（Toggle）控制位
		// 某些硅片在冷启动时 CYCCNTENA 需要一次干净的下降沿才能锁定。
		regCtrl.Set(0)
		arm.Asm("nop")
		regCtrl.Set(1)
		memoryBarrier()
	}

	return false
}

// Get 获取当前 CPU 周期数 (1 tick ≈ 13.8ns @ 72MHz)
// 这是自由运行的 32 位计数器，约 59.6 秒回绕一次；比较两个时刻时
// 应使用无符号差值并按 int32 解释（见 Ticker.Tick）。
func Get() uint32 {
	return regCycCnt.Get()
}

// IsEnabled 返回 DWT 是否已成功初始化并使能。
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

// DelayNs 纳秒级忙等延时。
// 先把纳秒换算成 CPU 周期，再轮询 CYCCNT 直到走过目标周期数。
// 忙等期间不睡眠、不进中断，适合 us 级短延时；ns 小于一个周期时
// 换算结果为 0，函数立即返回。若 DWT 不可用则直接返回。
func DelayNs(ns uint32) {
	if !Enable() {
		return
	}
	start := Get()
	target := NanosToCycles(ns)
	// 无符号减法在计数器回绕时仍能得到正确的已过周期数。
	for Get()-start < target {
		arm.Asm("nop")
	}
}

// MicrosToCycles 把微秒换算为周期数：cycles = us * cyclesPerMicros。
func MicrosToCycles(us uint32) uint32 {
	return us * cyclesPerMicros
}

// CyclesToMicros 把周期数换算为微秒（整数除法，向下取整）。
func CyclesToMicros(cycles uint32) uint32 {
	if cyclesPerMicros == 0 {
		return 0
	}
	return cycles / cyclesPerMicros
}

// DelayUs 微秒级忙等延时，原理同 DelayNs，但直接用缓存的
// cyclesPerMicros 相乘，省去一次 64 位除法和频率读取。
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

// Ticker 是基于 CYCCNT 的软件周期定时器：调用 Tick 时若已到达预定
// 时刻则返回 true，并推进到下一个周期。
type Ticker struct {
	next   uint32 // 下一次应触发的绝对周期时刻
	period uint32 // 周期长度（周期数）
}

// NewTicker 创建周期为 intervalUs 微秒的 Ticker，首次 Tick 会在
// 一个完整周期之后才触发（next 初始化为当前时刻）。
func NewTicker(intervalUs uint32) *Ticker {
	now := Get()
	cycles := MicrosToCycles(intervalUs)
	return &Ticker{next: now, period: cycles}
}

// Tick 检查是否到期；到期返回 true 并自动推进 next。
//
// 判定使用 int32(now-next) >= 0：无符号相减后转有符号，可正确处理
// 32 位计数器的回绕（只要调度间隔小于 2^31 个周期）。
//
// 推进方式为 next += period 而不是 next = now + period：
// 前者保持固定节拍，不会因为每次调用的微小延迟而累积漂移；
// 若上层处理耗时超过一个周期，下一次 Tick 会立即再次返回 true（追赶）。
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

// Tick2 与 Tick 相同，但使用调用方传入的 now（周期数），
// 便于在同一循环里让多个 Ticker 共享一次 Get() 读取。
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

// RemainingWithCycles 与 Remaining 相同，但使用调用方传入的 now，
// 避免重复读取 CYCCNT。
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
