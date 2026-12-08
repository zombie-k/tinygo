// Package encoder 读取电机轴上的增量式正交编码器。
//
// 硬件接口：把 STM32F103 的 TIM1–TIM4 配成编码器接口模式，A/B 相分别接
// 定时器的 CH1/CH2；引脚配为上拉输入（F103 的定时器输入走复用输入通路）。
// 解码：SMCR=0x0003 选择编码器模式 3，在 A、B 的上升沿和下降沿都计数，
// 即 4 倍频；16 位计数器（ARR=0xFFFF）会自然回绕。
// 单位：counts（4 倍频后的边沿数）。Get 返回本次增量，GetTotal 返回累计值。
// 边界：仅支持定时器 1–4，其他编号返回 nil；每个定时器的 CH1/CH2 固定在
// 硬件引脚上，传入别的引脚会在构造时 panic（静默读到 0 计数更难排查）。
// 直接写寄存器，只适用于 F103。
package encoder

import (
	"machine"
	"runtime/volatile"
	"unsafe"
)

// STM32F103 上把定时器切到正交编码器模式所需的寄存器地址。
const (
	RCC_BASE    = 0x40021000      // 复位与时钟控制
	RCC_APB1ENR = RCC_BASE + 0x1C // APB1 外设时钟使能
	RCC_APB2ENR = RCC_BASE + 0x18 // APB2 外设时钟使能

	TIM1_BASE = 0x40012C00
	TIM2_BASE = 0x40000000
	TIM3_BASE = 0x40000400
	TIM4_BASE = 0x40000800
)

// 定时器寄存器偏移。
const (
	TIM_CR1   = 0x00 // 控制寄存器 1
	TIM_SMCR  = 0x08 // 从模式控制寄存器
	TIM_SR    = 0x10 // 状态寄存器
	TIM_EGR   = 0x14 // 事件产生寄存器
	TIM_CCMR1 = 0x18 // 捕获/比较模式寄存器 1
	TIM_CCER  = 0x20 // 捕获/比较使能寄存器
	TIM_CNT   = 0x24 // 计数器
	TIM_PSC   = 0x28 // 预分频器
	TIM_ARR   = 0x2C // 自动重装寄存器
)

// HardwareEncoder 用定时器的编码器模式统计正交边沿。
// 计数覆盖 A/B 两相的四个边沿（4 倍频）。
type HardwareEncoder struct {
	timBase   uintptr
	lastCount int16 // 上次读取的 16 位计数器值
	total     int32 // 累计增量；长时间会话可能溢出回绕
}

// NewHardwareEncoder 把定时器（1–4）配置成 4 倍频正交解码器。
//
// 定时器的 CH1/CH2 固定在硬件复用引脚上：TIM1=PA8/PA9、TIM2=PA0/PA1、
// TIM3=PA6/PA7、TIM4=PB6/PB7。pinA/pinB 必须就是这对引脚；顺序可以交换，
// 交换只改变计数方向（正交解码的符号）。引脚不匹配会 panic，因为定时器
// 只会静默计 0，运行期很难发现；不支持的定时器编号返回 nil。
func NewHardwareEncoder(timer int, pinA, pinB machine.Pin) *HardwareEncoder {
	var (
		base     uintptr
		rccReg   uintptr
		clockBit uint32
		ch1, ch2 machine.Pin
		expect   string // 仅用于 panic 信息
	)
	switch timer {
	case 1:
		// TIM1 是高级定时器，挂在 APB2。
		base, rccReg, clockBit = TIM1_BASE, RCC_APB2ENR, 1<<11 // TIM1EN
		ch1, ch2, expect = machine.PA8, machine.PA9, "TIM1 expects CH1=PA8, CH2=PA9"
	case 2:
		base, rccReg, clockBit = TIM2_BASE, RCC_APB1ENR, 1<<0 // TIM2EN
		ch1, ch2, expect = machine.PA0, machine.PA1, "TIM2 expects CH1=PA0, CH2=PA1"
	case 3:
		base, rccReg, clockBit = TIM3_BASE, RCC_APB1ENR, 1<<1 // TIM3EN
		ch1, ch2, expect = machine.PA6, machine.PA7, "TIM3 expects CH1=PA6, CH2=PA7"
	case 4:
		base, rccReg, clockBit = TIM4_BASE, RCC_APB1ENR, 1<<2 // TIM4EN
		ch1, ch2, expect = machine.PB6, machine.PB7, "TIM4 expects CH1=PB6, CH2=PB7"
	default:
		return nil
	}

	// 先校验引脚再做任何配置：接到非复用引脚时定时器不会产生计数，
	// 启动期直接 panic 比运行期读到恒 0 更容易定位。
	if !((pinA == ch1 && pinB == ch2) || (pinA == ch2 && pinB == ch1)) {
		panic("encoder: " + expect)
	}

	// 引脚配为上拉输入；定时器输入走复用输入通路，无需额外 AF 配置。
	pinA.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pinB.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	enableClock(rccReg, clockBit)

	// 先把定时器停掉并显式清零预分频器与计数器，通过 UG 装载影子寄存器后再清除状态标志。
	reg16(base, TIM_CR1).Set(0)
	reg16(base, TIM_PSC).Set(0)
	reg16(base, TIM_ARR).Set(0xFFFF)
	reg16(base, TIM_CNT).Set(0)
	reg16(base, TIM_EGR).Set(0x0001)
	reg16(base, TIM_SR).Set(0)

	// 将 TI1 映射到 IC1、TI2 映射到 IC2，并开启最大输入滤波。
	// 0xF1F1：CC1S=01（IC1←TI1），IC1F=1111（f_DTS/32 采样、连续 8 次一致），
	// 高字节对通道 2 同理。滤波抑制电机换向和长线引入的毛刺。
	reg16(base, TIM_CCMR1).Set(0xF1F1)
	// 两通道均为非反相捕获（上升沿有效）；编码器模式下由模式 3 决定双边沿。
	reg16(base, TIM_CCER).Set(0x0000)
	// SMS=011（编码器模式 3）：根据两相电平在 A、B 的每个边沿计数，4 倍频。
	reg16(base, TIM_SMCR).Set(0x0003)
	// CEN=1，启动计数器。
	cr1 := reg16(base, TIM_CR1)
	cr1.Set(cr1.Get() | 0x0001)

	return &HardwareEncoder{
		timBase:   base,
		lastCount: int16(reg16(base, TIM_CNT).Get()),
	}
}

// Get 返回自上次调用以来的带符号计数增量。
// 两个 int16 相减再转 int32，利用二进制补码让 0xFFFF→0 这样的回绕也得到
// 正确的小增量（例如 -1），不会出现 ±65535 的跳变。
func (e *HardwareEncoder) Get() int32 {
	current := int16(reg16(e.timBase, TIM_CNT).Get())
	delta := int32(current - e.lastCount) // int16 环绕差，符号正确
	e.lastCount = current
	e.total += delta
	return delta
}

// GetTotal 返回自构造以来累计的带符号计数（4 倍频边沿数）。
// 累计值是 int32，约 ±2.1e9 个边沿后按补码回绕；长时间运行的上层代码
// 必须按环绕处理（或定期用差值归零），不能假设它永不溢出。
func (e *HardwareEncoder) GetTotal() int32 {
	return e.total
}

// enableClock 在指定的 RCC 使能寄存器里置位 mask，打开外设时钟。
// 使用 volatile 读-改-写避免被编译器优化或影响同寄存器里的其他外设时钟位。
func enableClock(reg uintptr, mask uint32) {
	p := (*volatile.Register32)(unsafe.Pointer(reg))
	p.Set(p.Get() | mask)
}

// reg16 返回 base+offset 处的 16 位定时器 volatile 寄存器指针。
// 定时器寄存器是 16 位宽，使用 volatile.Register16 防止 LLVM 缓存或重排 MMIO 访问。
func reg16(base uintptr, offset uintptr) *volatile.Register16 {
	return (*volatile.Register16)(unsafe.Pointer(base + offset))
}
