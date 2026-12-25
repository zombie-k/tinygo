//go:build tinygo

// Package encoder 将 STM32F103 定时器（TIM2/TIM3）配置为 4 倍频硬件正交编码器，
// 开启最大输入滤波（ICxF=1111，0xF1F1）抑制电机换向毛刺，并同时提供单拍增量与累计里程脉冲。
package encoder

import (
	"machine"
	"runtime/volatile"
	"unsafe"
)

const (
	rccBase    uintptr = 0x40021000
	rccAPB1ENR         = rccBase + 0x1C
	rccAPB2ENR         = rccBase + 0x18

	tim1Base uintptr = 0x40012C00
	tim2Base uintptr = 0x40000000
	tim3Base uintptr = 0x40000400
	tim4Base uintptr = 0x40000800

	timCR1   uintptr = 0x00
	timSMCR  uintptr = 0x08
	timSR    uintptr = 0x10
	timEGR   uintptr = 0x14
	timCCMR1 uintptr = 0x18
	timCCER  uintptr = 0x20
	timCNT   uintptr = 0x24
	timPSC   uintptr = 0x28
	timARR   uintptr = 0x2C
)

// HardwareEncoder 是单路 4 倍频硬件正交解码器句柄。
type HardwareEncoder struct {
	timBase   uintptr
	lastCount int16 // 上次读取的 16 位 CNT 快照
	total     int32 // 自构造/ResetTotal 起的累计带符号 4 倍频脉冲数
}

// NewHardwareEncoder 将定时器（1..4）配置为 4 倍频编码器模式（SMS=011，IC1F=IC2F=1111）。
// 仅接受与该定时器硬件 CH1/CH2 匹配的引脚（支持 A/B 互换），不匹配时在启动期 panic。
func NewHardwareEncoder(timer int, pinA, pinB machine.Pin) *HardwareEncoder {
	var (
		base     uintptr
		rccReg   uintptr
		clockBit uint32
		ch1, ch2 machine.Pin
	)
	switch timer {
	case 1:
		base, rccReg, clockBit = tim1Base, rccAPB2ENR, 1<<11
		ch1, ch2 = machine.PA8, machine.PA9
	case 2:
		base, rccReg, clockBit = tim2Base, rccAPB1ENR, 1<<0
		ch1, ch2 = machine.PA0, machine.PA1
	case 3:
		base, rccReg, clockBit = tim3Base, rccAPB1ENR, 1<<1
		ch1, ch2 = machine.PA6, machine.PA7
	case 4:
		base, rccReg, clockBit = tim4Base, rccAPB1ENR, 1<<2
		ch1, ch2 = machine.PB6, machine.PB7
	default:
		return nil
	}

	if !((pinA == ch1 && pinB == ch2) || (pinA == ch2 && pinB == ch1)) {
		panic("encoder: pin mismatch for timer")
	}

	pinA.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pinB.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	enableClock(rccReg, clockBit)

	reg16(base, timCR1).Set(0)
	reg16(base, timPSC).Set(0)
	reg16(base, timARR).Set(0xFFFF)
	reg16(base, timCNT).Set(0)
	reg16(base, timEGR).Set(0x0001)
	reg16(base, timSR).Set(0)

	// 0xF1F1：IC1<-TI1, IC2<-TI2，开启最大数字滤波（f_DTS/32，连续 8 次采样一致）
	reg16(base, timCCMR1).Set(0xF1F1)
	reg16(base, timCCER).Set(0x0000)
	reg16(base, timSMCR).Set(0x0003) // 编码器模式 3（双相四边沿计数）
	cr1 := reg16(base, timCR1)
	cr1.Set(cr1.Get() | 0x0001)

	return &HardwareEncoder{
		timBase:   base,
		lastCount: int16(reg16(base, timCNT).Get()),
	}
}

// Get 读取自上次调用以来的带符号增量（自动处理 16 位 CNT 回绕）并累加到 Total。
func (e *HardwareEncoder) Get() int32 {
	cur := int16(reg16(e.timBase, timCNT).Get())
	delta := int32(cur - e.lastCount)
	e.lastCount = cur
	e.total += delta
	return delta
}

// Total 返回累计带符号脉冲数（由 Get 持续累加，供里程追踪使用）。
func (e *HardwareEncoder) Total() int32 {
	return e.total
}

// ResetTotal 清零累计里程计数器（不影响 lastCount 与下一次增量）。
func (e *HardwareEncoder) ResetTotal() {
	e.total = 0
}

func enableClock(reg uintptr, mask uint32) {
	p := (*volatile.Register32)(unsafe.Pointer(reg))
	p.Set(p.Get() | mask)
}

func reg16(base, offset uintptr) *volatile.Register16 {
	return (*volatile.Register16)(unsafe.Pointer(base + offset))
}
