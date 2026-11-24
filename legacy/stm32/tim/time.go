package tim

import (
	"runtime/interrupt"
	"unsafe"
)

const (
	NANOSECOND  = 1
	MICROSECOND = 1000 * NANOSECOND
	MILLISECOND = 1000 * MICROSECOND
	SECOND      = 1000 * MILLISECOND
)

// --- TIM4 寄存器 (用于产生 1ms 唤醒中断) ---
const (
	RCC_APB1ENR = 0x4002101C
	TIM4_BASE   = 0x40000800
	TIM3_BASE   = 0x40000400

	TARGET_TIM_BASE = TIM4_BASE
	TIM_CR1         = TARGET_TIM_BASE + 0x00
	TIM_DIER        = TARGET_TIM_BASE + 0x0C // DMA/Interrupt Enable Register
	TIM_SR          = TARGET_TIM_BASE + 0x10 // Status Register
	TIM_PSC         = TARGET_TIM_BASE + 0x28
	TIM_ARR         = TARGET_TIM_BASE + 0x2C

	// STM32F103 TIM4 中断号 TIM3(29)
	IRQ_TIM = 30
)

func SetupWakeupTimer() {
	// 1. 开启 TIM4 时钟 (APB1ENR Bit 2)  (TIM3 1<<1)
	rcc := (*uint32)(unsafe.Pointer(uintptr(RCC_APB1ENR)))
	*rcc |= 1 << 2

	// 2. 配置分频 (72MHz -> 1MHz)
	psc := (*uint32)(unsafe.Pointer(uintptr(TIM_PSC)))
	*psc = 71

	// 3. 配置周期 (1MHz -> 1kHz = 1ms)
	arr := (*uint16)(unsafe.Pointer(uintptr(TIM_ARR)))
	*arr = 1000

	// 4. 开启更新中断 (UIE)
	dier := (*uint16)(unsafe.Pointer(uintptr(TIM_DIER)))
	*dier |= 1

	// 5. 注册中断服务函数
	intr := interrupt.New(IRQ_TIM, timISR)
	intr.Enable()

	// 6. 开启定时器
	cr1 := (*uint16)(unsafe.Pointer(uintptr(TIM_CR1)))
	*cr1 |= 1
}

// TIM4 中断回调
// 它的作用仅仅是唤醒 WFI，并清除标志位
func timISR(intr interrupt.Interrupt) {
	sr := (*uint16)(unsafe.Pointer(uintptr(TIM_SR)))
	// 清除 Update Interrupt Flag (Bit 0)
	// 如果不清除，一退出中断又会马上触发，导致死循环
	*sr &^= 1
}
