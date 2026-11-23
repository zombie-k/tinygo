// Package ultrasonic 通过 HC-SR04 超声波测距模块测量前方障碍物距离。
//
// HC-SR04 工作原理：
//  1. 触发：向 TRIG 引脚发送至少 10µs 的高电平脉冲（本驱动先拉低 2µs 以保证
//     明确的低电平起点，再拉高 10µs）。
//  2. 发射：模块内部换能器发出 8 个 40kHz 超声脉冲。
//  3. 回波：ECHO 引脚输出高电平，其宽度等于声波从发射到收到回波的总时间
//     （往返双程）。
//  4. 距离 = 声速 × 回波宽度 / 2（除以 2 是因为声波走了往返两段路程）。
//
// 计时使用 DWT (Data Watchpoint and Trace) 的 CYCCNT 周期计数器：72MHz 下
// 1 tick ≈ 13.8ns。在 ECHO 引脚的双边沿中断里记录上升沿/下降沿时间戳，
// 脉宽 = 下降沿计数 - 上升沿计数。相比 time.Now 或定时器输入捕获，这种方式
// 精度高、不占用额外外设，且软件开销极小。
//
// 声速取 343m/s（约 20°C 空气）：
//
//	距离(mm) = 脉宽(ns) × 343,000(mm/s) × 1e-9 / 2
//	         = 脉宽(ns) × 1715 / 10,000,000
//
// 采用整数运算的原因：Cortex-M 大多没有 FPU（或有但浮点运算代价高），整数
// 乘除在中断/主循环中更快，且没有浮点舍入误差累积。先乘 1715 再除 1e7 可避免
// 提前整除带来的截断误差；中间量用 int64，4m 量程对应约 23ms 脉宽，
// 23e6 × 1715 ≈ 4×10^10，已超出 uint32，必须用 64 位。
//
// 并发模型：中断只写 lastPulse/hasNewData，主循环用 atomic.Swap 取走新数据
// （消费即清零），单写者单读者且均为 32 位原子操作，无需关中断或加锁。
//
// 返回值语义：GetDistance 返回 -1 表示“自上次调用后没有新的完整回波”或 DWT
// 未启用，调用方应保留上次有效值或按超时处理，不要把 -1 当作 0 距离。
//
// 触发间隔：两次 Trigger 建议至少间隔 50ms（模块手册建议 >60ms 更稳妥），
// 以覆盖最大约 38ms 的回波时间并留出余波衰减时间，否则可能收到上一次的余波
// 或模块来不及响应。本包不强制节流，由调用方控制。
//
// 中断约束：echoISP 运行在中断上下文，只做计数读取和原子写，不调用延时、
// 打印、内存分配等阻塞操作，保证中断短小、不影响其他外设。
package ultrasonic

import (
	"github.com/zombie-k/tinygo/pkg/dwt"
	"machine"
	"sync/atomic"
)

/*
================================================================================
HC-SR04 时序与计算（先看这里）
================================================================================
TRIG  __|‾‾‾‾‾‾‾‾‾‾|________________________________________
         <-- 10µs -->
ECHO  ______________|‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|____________
                    |<---- 回波宽度 width ---->|
                    上升沿记录 DWT CYCCNT
                    下降沿再读 CYCCNT，差值 = width_cycles
--------------------------------------------------------------------------------
距离 = 声速 × 时间 / 2（往返双程）
     = 343,000 mm/s × (width_ns × 1e-9) / 2
     = width_ns × 1715 / 10,000,000   （mm，整数运算）
--------------------------------------------------------------------------------
示例：width = 1,000,000 ns（1ms）→ 1e6×1715/1e7 = 171.5 → 171mm。
最大 4m ≈ 23.3ms 回波；两次触发建议 ≥50ms，避免余波/未响应。
中断只做：记录上升沿、计算下降沿差值、原子发布；不做延时/打印/分配。
GetDistance() = -1 表示“没有新样本”，不是 0mm。
================================================================================
*/

// 中断与主循环共享的数据（均为 uint32，配合 sync/atomic 保证 32 位读写的原子性）。
var (
	startCycle uint32 // 上升沿的周期数 (DWT CYCCNT 时间戳)
	lastPulse  uint32 // 最近一次完整回波的脉宽（CPU 周期数）
	hasNewData uint32 // 1 表示 lastPulse 中有尚未被 GetDistance 消费的新样本
)

// 引脚默认值：PB12 接 TRIG，PB13 接 ECHO；可调用 Register 覆盖。
var (
	trigger = machine.PB12
	echo    = machine.PB13
)

// Register 绑定 TRIG/ECHO 引脚并注册回波中断。
//
// ECHO 配置为下拉输入（模块没有回波时保持低电平），并开启双边沿（PinToggle）
// 中断：上升沿记录计时起点，下降沿计算脉宽。DWT 未启用时无法计时，因此不注册
// 中断，此时 GetDistance 会一直返回 -1——调用前应先 dwt.Enable()（程序其它
// 部分通常已启用）。
func Register(_trigger, _echo machine.Pin) {
	trigger = _trigger
	echo = _echo

	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})

	if dwt.IsEnabled() {
		echo.SetInterrupt(machine.PinToggle, echoISP)
	}
}

// echoISP 是 ECHO 引脚的双边沿中断服务函数（在中断上下文中执行）：
//   - 上升沿：记录 DWT 周期计数作为计时起点；
//   - 下降沿：脉宽 = 当前计数 - 起点。diff > 500 个周期（72MHz 下约 7µs，
//     对应约 1.2mm）用于过滤毛刺/噪声产生的过短脉冲；若 startCycle==0
//     （没有捕获到上升沿，例如初始化前残留的下降沿）则直接丢弃。
//
// 计算完成后把周期数原子写入 lastPulse 并置位 hasNewData，通知主循环取数。
// 典型回波脉宽：10cm 约 580µs，4m 约 23ms。
func echoISP(pin machine.Pin) {
	now := dwt.Get()
	if pin.Get() {
		// [上升沿] Echo 变高，开始计时
		startCycle = now
	} else {
		// [下降沿] Echo 变低，结束计时
		// 只有在已经开始计时的情况下才计算
		if startCycle != 0 {
			diff := now - startCycle
			if diff > 500 {
				atomic.StoreUint32(&lastPulse, diff)
				atomic.StoreUint32(&hasNewData, 1)
			}
			startCycle = 0
		}
	}
}

// GetDistance 返回最近一次回波计算出的距离，单位 mm；-1 表示无新数据。
//
// 数据流：中断在下降沿写入 lastPulse 并置 hasNewData=1；这里用 atomic.Swap
// 原子地“取走”标志（读到 1 的同时清零），保证同一份样本只被计算一次。随后
// atomic.Load 读取 lastPulse——即便中断恰好写入更新的一次测量，也只会读到
// 完整的新值（32 位对齐原子读），不会出现高低位撕裂。
//
// 距离公式（往返双程，声速 343m/s ≈ 20°C 空气）：
//
//	d = v × t / 2 = 343,000 mm/s × (pulseNs × 1e-9 s) / 2
//	  = pulseNs × 1715 / 10,000,000   (mm)
//
// 全程整数运算：先乘 1715 再除 1e7，避免小数和提前截断；用 int64 承载中间
// 乘积（最大约 4×10^10），防止 32 位溢出。返回 -1 而不是 0，是为了让调用方
// 能区分“没有新测量”和“距离为 0”。
func GetDistance() int32 {
	if !dwt.IsEnabled() {
		return -1
	}

	if atomic.SwapUint32(&hasNewData, 0) == 1 {
		pulseCycles := atomic.LoadUint32(&lastPulse)
		pulseNs := dwt.CyclesToNanos(pulseCycles)
		// 3. 计算距离
		// 声速 ~ 343m/s = 343,000 mm/s = 0.000343 mm/ns
		// 距离 = (脉宽ns * 0.000343) / 2
		// 距离 = 脉宽ns * 0.0001715
		// 整数运算: (pulseNs * 1715) / 10,000,000

		return int32(int64(pulseNs) * 1715 / 10_000_000)
	}
	return -1
}

// Trigger 发送一次测距触发脉冲。
//
// 时序：TRIG 先拉低 2µs 保证明确的低电平起点，再拉高 10µs（HC-SR04 要求
// ≥10µs），然后拉低，模块随后自动发射 8 个 40kHz 脉冲并拉高 ECHO。
//
// 调用前清零 startCycle，避免用上一次遗留的时间戳计算本次脉宽。本函数只负责
// 发触发、不检查间隔：建议两次调用至少间隔 50ms（约 60ms 更稳妥），给足最大
// 约 38ms 的回波时间和余波衰减时间；节流由调用方负责。
func Trigger() {
	if !dwt.IsEnabled() {
		return
	}

	startCycle = 0

	trigger.Low()
	dwt.DelayNs(2000)
	trigger.High()
	dwt.DelayNs(10000)
	trigger.Low()
}
