// Package encoder 通过 STM32 定时器的硬件编码器接口对正交编码器计数，
// 实现零中断、零软件消抖的 4 倍频位置解码。
//
// # 硬件原理
//
// STM32 定时器支持 Encoder Mode：CH1/CH2 作为编码器 A/B 相输入，
// 从模式寄存器 SMCR 的 SMS=011 即 Encoder Mode 3，计数器在 TI1、TI2
// 的上升沿和下降沿都计数——A/B 两相各两个边沿，共 4 倍频（4x），
// 分辨率是单相单沿计数的 4 倍。
//
// CCMR1 写入 0xF1F1：每个字节的高 4 位 ICxF=0xF 是最大数字滤波器，
// 可滤除编码器抖动和毛刺；低 4 位 CCxS=01 表示把 TIx 映射到 ICx。
// ARR 设为 0xFFFF，让计数器使用 16 位全量程并在末尾回绕，尽量推迟
// 溢出。输入脚配置为上拉输入，兼容开漏输出的编码器。
//
// # 有符号增量与回绕
//
// 计数值按 16 位有符号（int16）解释：反转时计数器从 0 向下回绕到
// 0xFFFF、0xFFFE...，转成 int16 后自然得到负数，无需软件扩展位宽。
// Get 返回自上次读取以来的增量并更新 lastCount，即“读取即消费”。
// 两次读取之间转过的脉冲数必须小于 32768，否则 int16 差值会遇到
// ±32768 的符号歧义；按典型控制周期（10~20ms）这远大于实际转速。
package encoder

import (
	"machine"
	"unsafe"
)

/*
================================================================================
定时器编码器模式配置速查
================================================================================
寄存器/字段        值          作用
RCC_APB1ENR        对应 TIM 位   开启 TIM2/TIM3/TIM4 时钟（TIM1 在 APB2）
CR1                0            先停止计数器，准备配置
ARR                0xFFFF       16 位全量程，减少溢出
CCMR1              0xF1F1       IC1F/IC2F=0xF 最大滤波；CC1S/CC2S=01 映射 TI1/TI2
CCER               0x0000       不反相，上升沿有效
SMCR               0x0003       SMS=011：Encoder Mode 3，TI1/TI2 双边沿 4 倍频
CR1                |= 0x0001    使能计数器
--------------------------------------------------------------------------------
A/B 相每变化一次计数 ±1；4 倍频 = A、B 各上下沿都计数。
Get() 返回“自上次读取以来的 int16 有符号增量”，读取即消费。
示例：正转 100 个脉冲 → +100；反转 100 个 → -100（16 位回绕按 int16 解释）。
================================================================================
*/

// --- 寄存器定义 ---
const (
	RccBase    = 0x40021000     // Reset and Clock Control Register 系统总开关
	RccApb1EnR = RccBase + 0x1C // APB1 外设时钟使能寄存器 (TIM2/TIM3/TIM4)
	RccApb2EnR = RccBase + 0x18 // APB2 外设时钟使能寄存器 (TIM1)

	Tim1Base = 0x40012C00 // 高级定时器 TIM1（挂在 APB2）
	Tim2Base = 0x40000000 // 通用定时器 TIM2（挂在 APB1）
	Tim3Base = 0x40000400 // 通用定时器 TIM3（挂在 APB1）
	Tim4Base = 0x40000800 // 通用定时器 TIM4（挂在 APB1）
)

// --- STM32 寄存器偏移量 ---
const (
	TimCR1   = 0x00 // Control Register 1
	TimSMCR  = 0x08 // Slave mode control register
	TimCCMR1 = 0x18 // Capture/compare mode register 1
	TimCCER  = 0x20 // Capture/compare enable register
	TimCnt   = 0x24 // Counter register
	TimArr   = 0x2C // Auto-reload register
)

// HardwareEncoder 是硬件编码器句柄。
type HardwareEncoder struct {
	timBase   uintptr // 定时器寄存器基地址
	lastCount int16   // 上次读取的计数器值，用于计算增量
}

// NewHardwareEncoder 初始化硬件正交编码器
// timer: 指定使用哪个定时器 (1, 2, 3, 4)
// pinA, pinB: 对应的 GPIO 引脚 (仅用于初始化 Input 模式)
//
// 初始化顺序：GPIO 上拉输入 -> 打开定时器时钟 -> 配置编码器模式 ->
// 启动计数器。timer 不在 1..4 时返回 nil。
func NewHardwareEncoder(timer int, pinA, pinB machine.Pin) *HardwareEncoder {
	// 1. 配置 GPIO 为输入 (上拉或浮空)
	// 上拉可避免编码器开漏输出或断线时引脚浮空引入伪脉冲。
	pinA.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pinB.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	var base uintptr
	// 2. 开启定时器时钟：未使能时钟时对定时器寄存器的写入会被忽略。
	switch timer {
	case 1:
		base = Tim1Base
		// APB2ENR Bit 11 = TIM1 EN
		*(*uint32)(unsafe.Pointer(uintptr(RccApb2EnR))) |= 1 << 11
	case 2:
		base = Tim2Base
		// APB1ENR Bit 0 = TIM2 EN
		*(*uint32)(unsafe.Pointer(uintptr(RccApb1EnR))) |= 1 << 0
	case 3:
		base = Tim3Base
		// APB1ENR Bit 1 = TIM2 EN
		*(*uint32)(unsafe.Pointer(uintptr(RccApb1EnR))) |= 1 << 1
	case 4:
		base = Tim4Base
		// APB1ENR Bit 2 = TIM4 EN
		*(*uint32)(unsafe.Pointer(uintptr(RccApb1EnR))) |= 1 << 2
	default:
		return nil
	}

	// 3. 配置寄存器进入编码器模式
	// CR1: 重置（此时 CEN=0，计数器停止，便于安全配置）
	*reg16(base, TimCR1) = 0

	// ARR: 设为最大，防止溢出归零太快
	// 16 位计数器从 0 计到 0xFFFF 后回绕；量程越大，两次读取之间
	// 发生多次回绕的风险越小。
	*reg16(base, TimArr) = 0xFFFF

	// CCMR1: 配置 TI1FP1 和 TI2FP2 映射
	// CC1S = 01 (TI1 map to IC1)
	// CC2S = 01 (TI2 map to IC2)
	// 也就是写入 0x0101 -> 0000 0001 0000 0001
	// 此外可以配置滤波器 (IC1F/IC2F)，高四位。写入 0xFxxx 开启最大滤波抗噪
	// 即 0xF1F1：bit[7:4]=IC1F=0xF、bit[1:0]=CC1S=01，
	//           bit[15:12]=IC2F=0xF、bit[9:8]=CC2S=01。
	*reg16(base, TimCCMR1) = 0xF1F1

	// CCER: 设置触发极性 (不反相)
	// 默认 0 即可 (Rising edge)
	// CC1P=CC2P=0：TI1/TI2 均按上升沿有效，不反相；编码器模式 3
	// 再叠加下降沿，由硬件完成 4 倍频，软件无需干预。
	*reg16(base, TimCCER) = 0x0000

	// SMCR: 设置从模式为 Encoder Mode 3 (SMS=011)
	// 此时计数器会在 TI1 和 TI2 的双边沿都计数 (4倍频)
	// SMS=011 表示计数器由 TI1/TI2 两个边沿驱动，方向由两相相位
	// 关系自动决定（正转加、反转减）。
	*reg16(base, TimSMCR) = 0x0003

	// CR1: 开启计数器 (CEN=1)
	*reg16(base, TimCR1) |= 0x0001

	// 初始化 lastCount：记录启动瞬间的计数值，使第一次 Get 返回自
	// 初始化以来的增量而不是绝对位置。
	startVal := int16(*reg16(base, TimCnt))

	return &HardwareEncoder{
		timBase:   base,
		lastCount: startVal,
	}
}

// Get 返回自上一次 Get 以来编码器的有符号增量（脉冲数，已 4 倍频）。
// 读取即消费：内部 lastCount 会同步更新，重复调用不会重复计数。
// 16 位计数器回绕通过 int16 差值自动处理，调用周期内增量需 < 32768。
func (e *HardwareEncoder) Get() int32 {
	current := int16(*reg16(e.timBase, TimCnt))
	delta := int32(current - e.lastCount)
	e.lastCount = current
	return delta
}

// GetTotal 预留的累计计数接口；当前实现固定返回 0（未实现累计逻辑）。
func (e *HardwareEncoder) GetTotal() int32 {
	return 0
}

// reg16 把“基地址 + 偏移”转换为 16 位寄存器指针，用于 volatile 式读写。
// STM32 的 TIM 寄存器均为 32 位宽，这里只访问低 16 位；CNT/ARR 等
// 实际只使用低 16 位，因此按 uint16 访问是安全的。
func reg16(base uintptr, offset uintptr) *uint16 {
	return (*uint16)(unsafe.Pointer(base + offset))
}
