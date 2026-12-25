//go:build tinygo

// Package sonar 驱动 HC-SR04 超声波模块：EXTI 双沿中断 + DWT CYCCNT 微秒计时 + EMI 边沿熔断。
// 全程仅调用 dwt.MicrosToCycles / dwt.DelayUs / dwt.CyclesToMicros 与 32 位距离换算，
// 彻底杜绝 64 位软除法（__aeabi_uldivmod）。
package sonar

import (
	"machine"
	"runtime/interrupt"

	"github.com/zombie-k/tinygo/firmware/driver/dwt"
)

// DEFAULT_READ_TIMEOUT_US 是有效 Echo 脉宽上限（30,000 µs ≈ 5.1 m），超时视为无回波丢弃。
const DEFAULT_READ_TIMEOUT_US uint32 = 30_000

var (
	trigger = machine.NoPin
	echo    = machine.NoPin

	echoIRQ    bool
	echoEdges  uint8
	echoRising bool

	readTimeoutCycles uint32
	startCycle        uint32
	lastPulse         uint32
	hasNewData        uint32
)

// Register 配置 Trig（推挽输出）与 Echo（下拉输入）并启用 DWT。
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
		readTimeoutCycles = dwt.MicrosToCycles(DEFAULT_READ_TIMEOUT_US)
	}
}

// EnableIRQ 为 Echo 引脚挂载双沿中断（需先 Register 且 DWT 就绪）。
func EnableIRQ() {
	if echoIRQ || !dwt.IsEnabled() || echo == machine.NoPin {
		return
	}
	state := interrupt.Disable()
	echoEdges = 0
	echoRising = false
	startCycle = 0
	if echo.SetInterrupt(machine.PinToggle, echoISR) == nil {
		echoIRQ = true
	}
	interrupt.Restore(state)
}

func echoISR(pin machine.Pin) {
	// 单次正常回波仅 2 个沿；电机 EMI 连跳超 8 沿时主动关断 EXTI 熔断，保护主循环与看门狗。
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
		startCycle = now
		echoRising = true
		return
	}
	if echoRising {
		diff := now - startCycle
		// <=500 cycles（72MHz 下约 6.9µs）视为毛刺；>30ms 视为无回波超时。
		if diff > 500 && (readTimeoutCycles == 0 || diff <= readTimeoutCycles) {
			lastPulse = diff
			hasNewData = 1
		}
		echoRising = false
		startCycle = 0
	}
}

// Trigger 发出 2 µs 低 + 10 µs 高的 HC-SR04 触发脉冲（若 EMI 曾熔断 EXTI 则自动重挂）。
func Trigger() {
	if !dwt.IsEnabled() || trigger == machine.NoPin || echo == machine.NoPin {
		return
	}
	state := interrupt.Disable()
	echoRising = false
	startCycle = 0
	echoEdges = 0
	needIRQ := !echoIRQ
	interrupt.Restore(state)

	if needIRQ {
		EnableIRQ()
	}

	trigger.Low()
	dwt.DelayUs(2)
	trigger.High()
	dwt.DelayUs(10)
	trigger.Low()
}

// TryRead 非阻塞消费最新一次完整回波，返回单程距离（mm）；无新数据返回 -1。
func TryRead() int32 {
	state := interrupt.Disable()
	pulseCycles := lastPulse
	have := hasNewData != 0
	hasNewData = 0
	interrupt.Restore(state)

	if !have || (readTimeoutCycles > 0 && pulseCycles > readTimeoutCycles) {
		return -1
	}
	return DistanceFromPulseUs(dwt.CyclesToMicros(pulseCycles))
}
