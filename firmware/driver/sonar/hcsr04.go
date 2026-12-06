//go:build tinygo

// Package sonar 驱动 HC-SR04 类超声波测距模块，用 DWT 周期计数器计时。
//
// 硬件接口：Trig 为输出，Echo 为下拉输入。
// 时序：Trigger 先发 2 µs 低电平，再发 10 µs 高电平；模块随后把 Echo 拉高，
// 高电平宽度就是声波往返时间。
// 单位：内部用 CPU cycles 和 ns，对外的距离单位是 mm。
// 边界：宽度 ≤500 cycles（72 MHz 下约 6.9 µs）视为毛刺丢弃。
//
// 两种用法（Register 只配引脚+DWT，默认不挂中断）：
//   - 阻塞：Register → Read（轮询 Echo，无需中断）
//   - 非阻塞：Register → EnableIRQ → Trigger → 稍后 TryRead（车上 50ms 节拍）
package sonar

import (
	"runtime/interrupt"

	"machine"

	"github.com/zombie-k/tinygo/firmware/driver/dwt"
)

var (
	// 默认不绑定任何引脚，避免未调用 Register 时误踩 TB6612 PB12/PB13 方向脚。
	trigger = machine.NoPin
	echo    = machine.NoPin

	echoIRQ    bool  // EnableIRQ 成功后为 true
	echoEdges  uint8 // 本次测量已进 ISR 的次数；超限则关中断，防 Echo 噪声把 CPU 占死
	echoRising bool  // true 表示已捕获有效上升沿，避免 CYCCNT 恰好为 0 的 1/2^32 碰撞

	// readTimeoutCycles 是 DEFAULT_READ_TIMEOUT_NS 按当前主频换算的周期数，
	// 在 Register 里算一次，避免每次 Read 都做 NanosToCycles。
	readTimeoutCycles uint32

	// startCycle 是 Echo 上升沿的周期数。主循环 Trigger 会清零 echoRising，ISR 会
	// 写它；竞态最多丢掉一次半程测量，不会产出错误距离。
	startCycle uint32 // Echo 上升沿的 cycle 计数
	lastPulse  uint32 // 最近一次完整 Echo 脉宽的 cycle 数
	hasNewData uint32 // 1 表示 lastPulse 有未被消费的测量
	// lastPulse/hasNewData 只由 ISR 写、由 TryRead 在关中断临界区内读写，
	// 两边不会真正并发，所以用普通变量即可，无需 atomic。
)

// Register 配置 Trig/Echo 引脚并启用 DWT，不挂 Echo 中断。
// Echo 用下拉输入，避免模块未接时引脚悬空误触发。仅 Read 时到此即可；
// 非阻塞 Trigger/TryRead 还需再调 EnableIRQ。
func Register(_trigger, _echo machine.Pin) {
	if echoIRQ && echo != machine.NoPin {
		_ = echo.SetInterrupt(0, nil)
	}
	trigger = _trigger
	echo = _echo
	echoIRQ = false
	echoRising = false
	echoEdges = 0
	hasNewData = 0
	readTimeoutCycles = 0

	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})
	trigger.Low()

	if dwt.Enable() {
		readTimeoutCycles = dwt.NanosToCycles(DEFAULT_READ_TIMEOUT_NS)
	}
}

// EnableIRQ 为非阻塞路径挂上 Echo 双沿中断。须先 Register 且 DWT 可用；
// 只跑 Read 时不要调用。重复调用是空操作。
func EnableIRQ() {
	if echoIRQ || !dwt.IsEnabled() || echo == machine.NoPin {
		return
	}
	state := interrupt.Disable()
	echoEdges = 0
	echoRising = false
	startCycle = 0
	err := echo.SetInterrupt(machine.PinToggle, echoISP)
	if err == nil {
		echoIRQ = true
	}
	interrupt.Restore(state)
}

// echoISP 测量 Echo 脉宽：上升沿保存起始周期，下降沿发布宽度。
// 该函数在中断上下文运行，只做寄存器读取和普通变量写，不做打印或浮点；
// TryRead 侧在关中断临界区内读取，所以这里无需原子操作。
func echoISP(pin machine.Pin) {
	// 一次真实回波只有上升+下降两个沿。电机 EMI 会让 Echo 连跳，
	// 该中断优先级最高，不掐断的话主循环进不去，板载 LED 也不再翻转。
	echoEdges++
	if echoEdges > 8 {
		_ = pin.SetInterrupt(0, nil)
		echoIRQ = false
		echoRising = false
		startCycle = 0
		return
	}
	now := dwt.Get()
	if pin.Get() {
		// 上升沿：Echo 变高，开始计时。
		startCycle = now
		echoRising = true
		return
	}
	// 下降沿：Echo 变低，结束计时。
	if echoRising {
		diff := now - startCycle
		// 小于 500 cycles 为毛刺；超过 readTimeoutCycles（30ms ≈ 5m）为 HC-SR04 无回波超时脉宽
		// 或丢边沿后的跨周期伪脉宽，均丢弃避免发布错误距离或触发 uint32 回绕伪造近距障碍。
		if diff > 500 && (readTimeoutCycles == 0 || diff <= readTimeoutCycles) {
			// 先写宽度再置标志，保持“标志有效时宽度已就绪”的书写顺序。
			lastPulse = diff
			hasNewData = 1
		}
		echoRising = false
		startCycle = 0
	}
}

// pulseTrig 发送 HC-SR04 触发脉冲（低 2 µs、高 10 µs、再拉低），不触碰中断配置。
func pulseTrig() {
	trigger.Low()
	dwt.DelayNs(2000)
	trigger.High()
	dwt.DelayNs(10000)
	trigger.Low()
}

// Trigger 发出 HC-SR04 触发脉冲：低 2 µs、高 10 µs、再拉低。
// 同时清零 echoRising，丢弃可能残留的半程测量。DWT 未启用或未 Register 时直接返回。
// 非阻塞测距还需先 EnableIRQ，否则 TryRead 永远得不到回波。
func Trigger() {
	if !dwt.IsEnabled() || trigger == machine.NoPin || echo == machine.NoPin {
		return
	}

	// 在关中断临界区内复位状态，避免与残余 Echo 中断竞争。
	state := interrupt.Disable()
	echoRising = false
	startCycle = 0
	echoEdges = 0
	needIRQ := !echoIRQ
	interrupt.Restore(state)

	if needIRQ {
		EnableIRQ()
	}

	pulseTrig()
}

// TryRead 非阻塞：若有未被消费的回波则返回距离（mm），否则返回 -1。
// 消费是恰好一次语义：关中断后完成“检查 hasNewData → 复制 lastPulse →
// 清 hasNewData”，Echo ISR 不能在这三步之间插入。须先 EnableIRQ，并由
// Trigger 发起测量。
func TryRead() int32 {
	state := interrupt.Disable()
	pulseCycles := lastPulse
	have := hasNewData != 0
	hasNewData = 0
	interrupt.Restore(state)

	if !have {
		return -1
	}
	if readTimeoutCycles > 0 && pulseCycles > readTimeoutCycles {
		return -1
	}
	return DistanceFromPulseNs(dwt.CyclesToNanos(pulseCycles))
}

// DEFAULT_READ_TIMEOUT_NS 是 Read 的默认等待上限（30 ms）。
// HC-SR04 手册常见最大 Echo 约 38 ms；30 ms 约覆盖 5 m 往返，超时即视为无回波。
const DEFAULT_READ_TIMEOUT_NS uint32 = 30_000_000

// Read 阻塞测距：发 Trig 后轮询 Echo 高低电平，用 DWT 量脉宽。
// 只用 GPIO 电平，不依赖 Echo 中断；等待上限用 Register 缓存的
// readTimeoutCycles。成功返回距离（mm），DWT 未启用/超时/毛刺返回 -1。
//
// 与非阻塞 Trigger/TryRead 不要交错调用：若已 EnableIRQ，同一次回波可能也
// 被 ISR 记入 hasNewData；读完会清掉该共享状态，避免随后 TryRead 再读一遍。
func Read() int32 {
	if !dwt.IsEnabled() || readTimeoutCycles == 0 || trigger == machine.NoPin || echo == machine.NoPin {
		return -1
	}

	// 若上一次无回波高电平仍未落回，先等它结束，避免把尾段误测成近距障碍。
	waitStart := dwt.Get()
	for echo.Get() {
		if dwt.Get()-waitStart >= readTimeoutCycles {
			return -1
		}
	}

	// 阻塞轮询不依赖 Echo 中断，直接发触发脉冲，避免静默挂载中断。
	pulseTrig()

	t0 := dwt.Get()

	// 等上升沿（Echo 变高）。
	for !echo.Get() {
		if dwt.Get()-t0 >= readTimeoutCycles {
			return -1
		}
	}
	rise := dwt.Get()

	// 等下降沿（Echo 变低）。
	for echo.Get() {
		if dwt.Get()-t0 >= readTimeoutCycles {
			return -1
		}
	}
	fall := dwt.Get()

	// 清掉 ISR 可能刚写入的同一次脉冲，避免随后 TryRead 重复消费。
	state := interrupt.Disable()
	hasNewData = 0
	echoRising = false
	startCycle = 0
	interrupt.Restore(state)

	diff := fall - rise
	if diff <= 500 || diff > readTimeoutCycles {
		return -1
	}
	return DistanceFromPulseNs(dwt.CyclesToNanos(diff))
}
