// Package ultrasonic 驱动 HC-SR04 类超声波测距模块，用 DWT 周期计数器计时。
//
// 硬件接口：Trig 为输出，Echo 为下拉输入并挂双沿中断。
// 时序：Trigger 先发 2 µs 低电平，再发 10 µs 高电平；模块随后把 Echo 拉高，
// 高电平宽度就是声波往返时间。上升沿记录起始周期，下降沿用周期差得到脉宽。
// 单位：内部用 CPU cycles 和 ns，对外的距离单位是 mm。
// 边界：宽度 ≤500 cycles（72 MHz 下约 6.9 µs）视为毛刺丢弃；Take 以原子
// 交换尽力消费一次，swap 与读宽度之间到达的新回波可能造成重复或丢失；
// DWT 未启用时不安装 Echo 中断，Trigger 空转。
package ultrasonic

import (
	"sync/atomic"

	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"machine"
)

var (
	trigger = machine.PB12
	echo    = machine.PB13

	// startCycle 是 Echo 上升沿的周期数。主循环 Trigger 会清零它，ISR 会
	// 写它；竞态最多丢掉一次半程测量，不会产出错误距离。
	startCycle uint32 // Echo 上升沿的 cycle 计数
	lastPulse  uint32 // 最近一次完整 Echo 脉宽的 cycle 数
	hasNewData uint32 // 1 表示 lastPulse 有未被消费的测量
)

// Register 配置 Trig/Echo 引脚并使能 Echo 中断。
// Echo 用下拉输入，避免模块未接时引脚悬空误触发。DWT 是计时基准，所以在这里
// 一并启用；DWT 启用失败则不挂中断，后续 Trigger/Take 都不会产生数据。
func Register(_trigger, _echo machine.Pin) {
	trigger = _trigger
	echo = _echo

	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})

	if dwt.Enable() {
		echo.SetInterrupt(machine.PinToggle, echoISP) // 上升、下降沿都进中断
	}
}

// echoISP 测量 Echo 脉宽：上升沿保存起始周期，下降沿发布宽度。
// 该函数在中断上下文运行，只做寄存器读取和原子写，不做打印或浮点。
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
			// 先写宽度再置标志：Take 先清标志再读宽度，保证两者配对。
			atomic.StoreUint32(&lastPulse, diff)
			atomic.StoreUint32(&hasNewData, 1)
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

// Take 返回最新距离（mm）以及是否有新测量。消费是尽力而为的一次性语义：
// 先用原子交换清标志再读脉宽，两个并发调用者最多只有一个能拿到数据；若新
// 回波恰好落在 swap 与 load 之间，可能重复返回同一测量或丢失一次测量。
func Take() (mm int32, ok bool) {
	if atomic.SwapUint32(&hasNewData, 0) != 1 {
		return 0, false
	}

	pulseCycles := atomic.LoadUint32(&lastPulse)
	pulseNs := dwt.CyclesToNanos(pulseCycles)

	// 声速约 343 m/s = 343000 mm/s = 0.000343 mm/ns。
	// 距离 = pulseNs * 0.000343 / 2 = pulseNs * 1715 / 10^7（往返除以 2）。
	// 用 int64 做乘法：pulseNs 可达数秒量级，pulseNs*1715 会溢出 int32。
	return int32(int64(pulseNs) * 1715 / 10_000_000), true
}
