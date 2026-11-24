//go:build tinygo

// Package ultrasonic 驱动 HC-SR04 类超声波测距模块，用 DWT 周期计数器计时。
//
// 硬件接口：Trig 为输出，Echo 为下拉输入并挂双沿中断。
// 时序：Trigger 先发 2 µs 低电平，再发 10 µs 高电平；模块随后把 Echo 拉高，
// 高电平宽度就是声波往返时间。上升沿记录起始周期，下降沿用周期差得到脉宽。
// 单位：内部用 CPU cycles 和 ns，对外的距离单位是 mm。
// 边界：宽度 ≤500 cycles（72 MHz 下约 6.9 µs）视为毛刺丢弃；Take 在关中断
// 临界区内完成“检查标志 → 读脉宽 → 清标志”，Echo ISR 无法插入，因此每次
// 测量恰好被消费一次，不会重复也不会被覆盖；DWT 未启用时不安装 Echo 中断，
// Trigger 空转。
//
// 两种用法：
//   - 非阻塞：Trigger → 稍后 Take（车上 50ms 节拍；依赖 Echo 双沿中断）
//   - 同步阻塞：Measure 轮询 Echo 电平计时，不走中断路径（示例/调试用）
package ultrasonic

import (
	"runtime/interrupt"

	"github.com/zombie-k/tinygo/firmware/drivers/dwt"
	"machine"
)

var (
	trigger = machine.PB12
	echo    = machine.PB13

	// echoIRQ 表示 Register 已为 Echo 挂上双沿中断（非阻塞路径）。
	echoIRQ bool

	// startCycle 是 Echo 上升沿的周期数。主循环 Trigger 会清零它，ISR 会
	// 写它；竞态最多丢掉一次半程测量，不会产出错误距离。
	startCycle uint32 // Echo 上升沿的 cycle 计数
	lastPulse  uint32 // 最近一次完整 Echo 脉宽的 cycle 数
	hasNewData uint32 // 1 表示 lastPulse 有未被消费的测量
	// lastPulse/hasNewData 只由 ISR 写、由 Take 在关中断临界区内读写，
	// 两边不会真正并发，所以用普通变量即可，无需 atomic。
)

// Register 配置 Trig/Echo 引脚并使能 Echo 中断。
// Echo 用下拉输入，避免模块未接时引脚悬空误触发。DWT 是计时基准，所以在这里
// 一并启用；DWT 启用失败则不挂中断，后续 Trigger/Take 都不会产生数据。
// Measure 同步路径不依赖这里挂的中断，但同样需要 DWT。
func Register(_trigger, _echo machine.Pin) {
	trigger = _trigger
	echo = _echo
	echoIRQ = false

	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})

	if dwt.Enable() {
		echo.SetInterrupt(machine.PinToggle, echoISP) // 上升、下降沿都进中断
		echoIRQ = true
	}
}

// echoISP 测量 Echo 脉宽：上升沿保存起始周期，下降沿发布宽度。
// 该函数在中断上下文运行，只做寄存器读取和普通变量写，不做打印或浮点；
// Take 侧在关中断临界区内读取，所以这里无需原子操作。
func echoISP(pin machine.Pin) {
	now := dwt.Get()
	if pin.Get() {
		// 上升沿：Echo 变高，开始计时。
		startCycle = now
		return
	}
	// 下降沿：Echo 变低，结束计时。
	if startCycle != 0 {
		diff := now - startCycle
		// 小于 500 cycles 的脉冲是噪声；无符号减法同时正确处理 CYCCNT 回绕。
		if diff > 500 {
			// 先写宽度再置标志，保持“标志有效时宽度已就绪”的书写顺序。
			lastPulse = diff
			hasNewData = 1
		}
		startCycle = 0
	}
}

// Trigger 发出 HC-SR04 触发脉冲：低 2 µs、高 10 µs、再拉低。
// 同时清零 startCycle，丢弃可能残留的半程测量。DWT 未启用时直接返回，因为
// 没有时基就无法生成精确脉冲，也没有安装 Echo 中断。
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

// Take 返回最新距离（mm）以及是否有新测量。
// 消费是恰好一次语义：关中断后完成“检查 hasNewData → 复制 lastPulse →
// 清 hasNewData”，Echo ISR 不能在这三步之间插入，因此不会把同一次测量返回
// 两遍，也不会丢掉已发布的数据；随后按本次副本换算距离。关中断时间只有几条
// 指令，不会影响 Echo 双沿捕获。
func Take() (mm int32, ok bool) {
	state := interrupt.Disable()
	pulseCycles := lastPulse
	have := hasNewData != 0
	hasNewData = 0
	interrupt.Restore(state)

	if !have {
		return 0, false
	}

	return DistanceFromPulseNs(dwt.CyclesToNanos(pulseCycles)), true
}

// DEFAULT_MEASURE_TIMEOUT_NS 是 Measure 的默认等待上限（30 ms）。
// HC-SR04 手册常见最大 Echo 约 38 ms；30 ms 约覆盖 5 m 往返，超时即视为无回波。
const DEFAULT_MEASURE_TIMEOUT_NS uint32 = 30_000_000

// Measure 同步阻塞测距：发 Trig 后轮询 Echo 高低电平，用 DWT 量脉宽。
// 不经过 Echo ISR，也不调用 Take/interrupt.Disable。timeoutNs≤0 时用
// DEFAULT_MEASURE_TIMEOUT_NS。
//
// 若 Register 已挂 Echo 中断，测量期间会暂时摘掉该脚回调，测完再挂回，
// 避免 ISR 与轮询抢同一沿、弄脏非阻塞路径的 hasNewData。DWT 未启用或
// 超时/毛刺返回 (0, false)。
func Measure(timeoutNs int64) (mm int32, ok bool) {
	if !dwt.IsEnabled() {
		return 0, false
	}

	ns := DEFAULT_MEASURE_TIMEOUT_NS
	if timeoutNs > 0 {
		if timeoutNs > int64(^uint32(0)) {
			ns = ^uint32(0)
		} else {
			ns = uint32(timeoutNs)
		}
	}

	// 摘掉 Echo 中断：同步路径只认轮询结果。
	if echoIRQ {
		_ = echo.SetInterrupt(0, nil)
	}
	defer func() {
		hasNewData = 0
		startCycle = 0
		if echoIRQ {
			_ = echo.SetInterrupt(machine.PinToggle, echoISP)
		}
	}()

	trigger.Low()
	dwt.DelayNs(2000)
	trigger.High()
	dwt.DelayNs(10000)
	trigger.Low()

	limit := dwt.NanosToCycles(ns)
	t0 := dwt.Get()

	// 等上升沿（Echo 变高）。
	for !echo.Get() {
		if dwt.Get()-t0 >= limit {
			return 0, false
		}
	}
	rise := dwt.Get()

	// 等下降沿（Echo 变低）。
	for echo.Get() {
		if dwt.Get()-t0 >= limit {
			return 0, false
		}
	}
	fall := dwt.Get()

	diff := fall - rise
	if diff <= 500 {
		return 0, false
	}
	return DistanceFromPulseNs(dwt.CyclesToNanos(diff)), true
}
