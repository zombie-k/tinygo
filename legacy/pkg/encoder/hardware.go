package encoder

import (
	"machine"
	"unsafe"
)

// --- 寄存器定义 ---
const (
	RCC_BASE      = 0x40021000      // Reset and Clock Control Register 系统总开关
	RCC_APB1_EN_R = RCC_BASE + 0x1C // APB1 外设时钟使能寄存器(TIM1)
	RCC_APB2_EN_R = RCC_BASE + 0x18 // APB2 外设时钟使能寄存器(TIM2, TIM3)

	TIM1_BASE = 0x40012C00
	TIM2_BASE = 0x40000000
	TIM3_BASE = 0x40000400
	TIM4_BASE = 0x40000800
)

// --- STM32 寄存器偏移量 ---
const (
	TIM_CR1   = 0x00 // Control Register 1
	TIM_SMCR  = 0x08 // Slave mode control register
	TIM_CCMR1 = 0x18 // Capture/compare mode register 1
	TIM_CCER  = 0x20 // Capture/compare enable register
	TIM_CNT   = 0x24 // Counter register
	TIM_ARR   = 0x2C // Auto-reload register
)

type HardwareEncoder struct {
	timBase   uintptr
	lastCount int16
}

// NewHardwareEncoder 初始化硬件正交编码器
// timer: 指定使用哪个定时器 (1, 2, 3, 4)
// pinA, pinB: 对应的 GPIO 引脚 (仅用于初始化 Input 模式)
func NewHardwareEncoder(timer int, pinA, pinB machine.Pin) *HardwareEncoder {
	// 1. 配置 GPIO 为输入 (上拉或浮空)
	pinA.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pinB.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	var base uintptr
	// 2. 开启定时器时钟
	switch timer {
	case 1:
		base = TIM1_BASE
		// APB2ENR Bit 11 = TIM1 EN
		*(*uint32)(unsafe.Pointer(uintptr(RCC_APB2_EN_R))) |= 1 << 11
	case 2:
		base = TIM2_BASE
		// APB1ENR Bit 0 = TIM2 EN
		*(*uint32)(unsafe.Pointer(uintptr(RCC_APB1_EN_R))) |= 1 << 0
	case 3:
		base = TIM3_BASE
		// APB1ENR Bit 1 = TIM2 EN
		*(*uint32)(unsafe.Pointer(uintptr(RCC_APB1_EN_R))) |= 1 << 1
	case 4:
		base = TIM4_BASE
		// APB1ENR Bit 2 = TIM4 EN
		*(*uint32)(unsafe.Pointer(uintptr(RCC_APB1_EN_R))) |= 1 << 2
	default:
		return nil
	}

	// 3. 配置寄存器进入编码器模式
	// CR1: 重置
	*reg16(base, TIM_CR1) = 0

	// ARR: 设为最大，防止溢出归零太快
	*reg16(base, TIM_ARR) = 0xFFFF

	// CCMR1: 配置 TI1FP1 和 TI2FP2 映射
	// CC1S = 01 (TI1 map to IC1)
	// CC2S = 01 (TI2 map to IC2)
	// 也就是写入 0x0101 -> 0000 0001 0000 0001
	// 此外可以配置滤波器 (IC1F/IC2F)，高四位。写入 0xFxxx 开启最大滤波抗噪
	*reg16(base, TIM_CCMR1) = 0xF1F1

	// CCER: 设置触发极性 (不反相)
	// 默认 0 即可 (Rising edge)
	*reg16(base, TIM_CCER) = 0x0000

	// SMCR: 设置从模式为 Encoder Mode 3 (SMS=011)
	// 此时计数器会在 TI1 和 TI2 的双边沿都计数 (4倍频)
	*reg16(base, TIM_SMCR) = 0x0003

	// CR1: 开启计数器 (CEN=1)
	*reg16(base, TIM_CR1) |= 0x0001

	// 初始化 lastCount
	startVal := int16(*reg16(base, TIM_CNT))

	return &HardwareEncoder{
		timBase:   base,
		lastCount: startVal,
	}
}

func (e *HardwareEncoder) Get() int32 {
	current := int16(*reg16(e.timBase, TIM_CNT))
	delta := int32(current - e.lastCount)
	e.lastCount = current
	return delta
}

func (e *HardwareEncoder) GetTotal() int32 {
	return 0
}

func reg16(base uintptr, offset uintptr) *uint16 {
	return (*uint16)(unsafe.Pointer(base + offset))
}
