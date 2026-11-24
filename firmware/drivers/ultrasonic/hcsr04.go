//go:build tinygo

// Package ultrasonic 驱动 HC-SR04 类超声波测距模块，用 DWT 周期计数器计时。
//
// 硬件接口：Trig 为输出，Echo 为下拉输入。
// 时序：Trigger 先发 2 µs 低电平，再发 10 µs 高电平；模块随后把 Echo 拉高，
// 高电平宽度就是声波往返时间。
// 单位：内部用 CPU cycles 和 ns，对外的距离单位是 mm。
// 边界：宽度 ≤500 cycles（72 MHz 下约 6.9 µs）视为毛刺丢弃。
//
// 两种用法（Register 只配引脚+DWT，默认不挂中断）：
//   - 同步阻塞：Register → Measure（轮询 Echo，无需中断）
//   - 非阻塞：Register → EnableIRQ → Trigger → 稍后 Take（车上 50ms 节拍）
package ultrasonic

import (
	"runtime/interrupt"

	"machine"

	"github.com/zombie-k/tinygo/firmware/drivers/dwt"
)

var (
	trigger = machine.PB12
	echo    = machine.PB13

	echoIRQ bool // EnableIRQ 成功后为 true

	// startCycle 是 Echo 上升沿的周期数。主循环 Trigger 会清零它，ISR 会
	// 写它；竞态最多丢掉一次半程测量，不会产出错误距离。
	startCycle uint32 // Echo 上升沿的 cycle 计数
	lastPulse  uint32 // 最近一次完整 Echo 脉宽的 cycle 数
	hasNewData uint32 // 1 表示 lastPulse 有未被消费的测量
	// lastPulse/hasNewData 只由 ISR 写、由 Take 在关中断临界区内读写，
	// 两边不会真正并发，所以用普通变量即可，无需 atomic。
)

// Register 配置 Trig/Echo 引脚并启用 DWT，不挂 Echo 中断。
// Echo 用下拉输入，避免模块未接时引脚悬空误触发。仅 Measure 时到此即可；
// 非阻塞 Trigger/Take 还需再调 EnableIRQ。
func Register(_trigger, _echo machine.Pin) {
	trigger = _trigger
	echo = _echo
	echoIRQ = false

	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})

	_ = dwt.Enable()
}

// EnableIRQ 为非阻塞路径挂上 Echo 双沿中断。须先 Register 且 DWT 可用；
// 只跑 Measure 时不要调用。重复调用是空操作。
func EnableIRQ() {
	if echoIRQ || !dwt.IsEnabled() {
		return
	}
	echo.SetInterrupt(machine.PinToggle, echoISP)
	echoIRQ = true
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
// 同时清零 startCycle，丢弃可能残留的半程测量。DWT 未启用时直接返回。
// 非阻塞测距还需先 EnableIRQ，否则 Take 永远得不到回波。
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

// Take 返回最新距离（mm）；无新测量返回 -1。
// 消费是恰好一次语义：关中断后完成“检查 hasNewData → 复制 lastPulse →
// 清 hasNewData”，Echo ISR 不能在这三步之间插入，因此不会把同一次测量返回
// 两遍，也不会丢掉已发布的数据；随后按本次副本换算距离。关中断时间只有几条
// 指令，不会影响 Echo 双沿捕获。
func Take() int32 {
	state := interrupt.Disable()
	pulseCycles := lastPulse
	have := hasNewData != 0
	hasNewData = 0
	interrupt.Restore(state)

	if !have {
		return -1
	}
	return DistanceFromPulseNs(dwt.CyclesToNanos(pulseCycles))
}

// DEFAULT_MEASURE_TIMEOUT_NS 是 Measure 的默认等待上限（30 ms）。
// HC-SR04 手册常见最大 Echo 约 38 ms；30 ms 约覆盖 5 m 往返，超时即视为无回波。
const DEFAULT_MEASURE_TIMEOUT_NS uint32 = 30_000_000

// Measure 同步阻塞测距：发 Trig 后轮询 Echo 高低电平，用 DWT 量脉宽。
// 只用 GPIO 电平，不开关中断、不走 Take；等待上限固定为
// DEFAULT_MEASURE_TIMEOUT_NS。成功返回距离（mm），DWT 未启用/超时/毛刺返回 -1。
//
// 与非阻塞 Trigger/Take 不要交错调用：若 Register 已挂 Echo ISR，同一次
// 回波可能也被 ISR 记入 hasNewData；测完会清掉该共享状态，避免随后 Take
// 把同一次脉冲再读一遍。
func Measure() int32 {
	if !dwt.IsEnabled() {
		return -1
	}

	trigger.Low()
	dwt.DelayNs(2000)
	trigger.High()
	dwt.DelayNs(10000)
	trigger.Low()

	limit := dwt.NanosToCycles(DEFAULT_MEASURE_TIMEOUT_NS)
	t0 := dwt.Get()

	// 等上升沿（Echo 变高）。
	for !echo.Get() {
		if dwt.Get()-t0 >= limit {
			return -1
		}
	}
	rise := dwt.Get()

	// 等下降沿（Echo 变低）。
	for echo.Get() {
		if dwt.Get()-t0 >= limit {
			return -1
		}
	}
	fall := dwt.Get()

	// 清掉 ISR 可能刚写入的同一次脉冲，避免随后 Take 重复消费。
	hasNewData = 0
	startCycle = 0

	diff := fall - rise
	if diff <= 500 {
		return -1
	}
	return DistanceFromPulseNs(dwt.CyclesToNanos(diff))
}
