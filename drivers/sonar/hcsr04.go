//go:build tinygo

package sonar

import (
	"sync/atomic"

	"github.com/zombie-k/tinygo/pkg/dwt"
	"machine"
)

/*
================================================================================
HC-SR04 硬件时序
================================================================================
TRIG  __|‾‾ 10µs ‾‾|________________
ECHO  ______________|‾‾ width ‾‾‾‾|__
                    上升沿记 DWT 周期
                    下降沿算差值并原子发布
--------------------------------------------------------------------------------
Trigger 先拉低 2µs 保证明确起点，再拉高 10µs。
Read 用 atomic.Swap 消费新样本（消费即清零），无锁、无阻塞。
================================================================================
*/

// HCSR04 是 HC-SR04 的硬件实现。
type HCSR04 struct {
	trigger machine.Pin
	echo    machine.Pin

	startCycle uint32
	lastPulse  uint32
	hasNewData uint32
}

// NewHCSR04 配置 Trig/Echo 并注册 Echo 双边沿中断（需要 DWT）。
func NewHCSR04(trigger, echo machine.Pin) *HCSR04 {
	h := &HCSR04{trigger: trigger, echo: echo}
	h.trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})
	h.echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	if dwt.Enable() {
		h.echo.SetInterrupt(machine.PinToggle, h.echoISR)
	}
	return h
}

// echoISR 在 Echo 上升沿记录起点，下降沿计算脉宽并原子发布。
func (h *HCSR04) echoISR(pin machine.Pin) {
	now := dwt.Get()
	if pin.Get() {
		h.startCycle = now
		return
	}
	if h.startCycle == 0 {
		return
	}
	diff := now - h.startCycle
	h.startCycle = 0
	if diff > 500 { // 过滤极短毛刺（约 7µs @72MHz）
		atomic.StoreUint32(&h.lastPulse, diff)
		atomic.StoreUint32(&h.hasNewData, 1)
	}
}

// Trigger 发送 10µs 高电平触发脉冲。
func (h *HCSR04) Trigger() {
	if !dwt.Enable() {
		return
	}
	h.startCycle = 0
	h.trigger.Low()
	dwt.DelayNs(2000)
	h.trigger.High()
	dwt.DelayNs(10000)
	h.trigger.Low()
}

// Read 取走最近一次完整回波；没有新样本时 Valid=false。
func (h *HCSR04) Read() Reading {
	if !dwt.IsEnabled() {
		return Reading{}
	}
	if atomic.SwapUint32(&h.hasNewData, 0) == 0 {
		return Reading{}
	}
	cycles := atomic.LoadUint32(&h.lastPulse)
	if cycles == 0 {
		return Reading{}
	}
	ns := int64(dwt.CyclesToNanos(cycles))
	mm := PulseNanosToMM(ns)
	return Reading{DistanceMM: mm, Valid: ValidMM(mm)}
}
