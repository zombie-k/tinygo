// Package encoder 读取电机轴上的增量式正交编码器。
//
// 硬件接口：把 STM32F103 的 TIM1–TIM4 配成编码器接口模式，A/B 相分别接
// 定时器的 CH1/CH2；引脚配为上拉输入（F103 的定时器输入走复用输入通路）。
// 解码：SMCR=0x0003 选择编码器模式 3，在 A、B 的上升沿和下降沿都计数，
// 即 4 倍频；16 位计数器（ARR=0xFFFF）会自然回绕。
// 单位：counts（4 倍频后的边沿数）。Get 返回本次增量，GetTotal 返回累计值。
// 边界：仅支持定时器 1–4，其他编号返回 nil；直接写寄存器，只适用于 F103。
package encoder

import (
	"machine"
	"unsafe"
)

// STM32F103 上把定时器切到正交编码器模式所需的寄存器地址。
const (
	rccBase    = 0x40021000     // 复位与时钟控制
	rccApb1EnR = rccBase + 0x1C // APB1 外设时钟使能
	rccApb2EnR = rccBase + 0x18 // APB2 外设时钟使能

	tim1Base = 0x40012C00
	tim2Base = 0x40000000
	tim3Base = 0x40000400
	tim4Base = 0x40000800
)

// 定时器寄存器偏移。
const (
	timCR1   = 0x00 // 控制寄存器 1
	timSMCR  = 0x08 // 从模式控制寄存器
	timCCMR1 = 0x18 // 捕获/比较模式寄存器 1
	timCCER  = 0x20 // 捕获/比较使能寄存器
	timCNT   = 0x24 // 计数器
	timARR   = 0x2C // 自动重装寄存器
)

// HardwareEncoder 用定时器的编码器模式统计正交边沿。
// 计数覆盖 A/B 两相的四个边沿（4 倍频）。
type HardwareEncoder struct {
	timBase   uintptr
	lastCount int16 // 上次读取的 16 位计数器值
	total     int32 // 累计增量；长时间会话可能溢出回绕
}

// NewHardwareEncoder 把定时器（1–4）配置成 4 倍频正交解码器，pinA 接
// 定时器 CH1、pinB 接 CH2。不支持的定时器编号返回 nil。
//
// 注意：pinA/pinB 只被配置为上拉输入；定时器实际采样的是该定时器固定的
// 复用引脚，调用方必须传入与所选定时器通道对应的引脚。
func NewHardwareEncoder(timer int, pinA, pinB machine.Pin) *HardwareEncoder {
	pinA.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pinB.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	var base uintptr
	switch timer {
	case 1:
		// TIM1 是高级定时器，挂在 APB2。
		base = tim1Base
		enableClock(rccApb2EnR, 1<<11) // TIM1EN
	case 2:
		base = tim2Base
		enableClock(rccApb1EnR, 1<<0) // TIM2EN
	case 3:
		base = tim3Base
		enableClock(rccApb1EnR, 1<<1) // TIM3EN
	case 4:
		base = tim4Base
		enableClock(rccApb1EnR, 1<<2) // TIM4EN
	default:
		return nil
	}

	// 先把定时器停掉并复位计数，ARR 设为满量程，让回绕间隔尽可能长。
	*reg16(base, timCR1) = 0
	*reg16(base, timARR) = 0xFFFF

	// 将 TI1 映射到 IC1、TI2 映射到 IC2，并开启最大输入滤波。
	// 0xF1F1：CC1S=01（IC1←TI1），IC1F=1111（f_DTS/32 采样、连续 8 次一致），
	// 高字节对通道 2 同理。滤波抑制电机换向和长线引入的毛刺。
	*reg16(base, timCCMR1) = 0xF1F1
	// 两通道均为非反相捕获（上升沿有效）；编码器模式下由模式 3 决定双边沿。
	*reg16(base, timCCER) = 0x0000
	// SMS=011（编码器模式 3）：根据两相电平在 A、B 的每个边沿计数，4 倍频。
	*reg16(base, timSMCR) = 0x0003
	// CEN=1，启动计数器。
	*reg16(base, timCR1) |= 0x0001

	return &HardwareEncoder{
		timBase:   base,
		lastCount: int16(*reg16(base, timCNT)),
	}
}

// Get 返回自上次调用以来的带符号计数增量。
// 两个 int16 相减再转 int32，利用二进制补码让 0xFFFF→0 这样的回绕也得到
// 正确的小增量（例如 -1），不会出现 ±65535 的跳变。
func (e *HardwareEncoder) Get() int32 {
	current := int16(*reg16(e.timBase, timCNT))
	delta := int32(current - e.lastCount) // int16 环绕差，符号正确
	e.lastCount = current
	e.total += delta
	return delta
}

// GetTotal 返回自构造以来累计的带符号计数（4 倍频边沿数）。
func (e *HardwareEncoder) GetTotal() int32 {
	return e.total
}

// enableClock 在指定的 RCC 使能寄存器里置位 mask，打开外设时钟。
// 读-改-写避免影响同寄存器里的其他外设时钟位。
func enableClock(reg uintptr, mask uint32) {
	p := (*uint32)(unsafe.Pointer(reg))
	*p |= mask
}

// reg16 返回 base+offset 处的 16 位定时器寄存器指针。
// 定时器寄存器是 16 位宽，用 uint16 访问可避免高位保留位被误写。
func reg16(base uintptr, offset uintptr) *uint16 {
	return (*uint16)(unsafe.Pointer(base + offset))
}
