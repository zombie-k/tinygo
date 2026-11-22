package hardware

import (
	"device/stm32"
	"machine"
	"runtime/interrupt"
)

// DMAChannel DMA通道
type DMAChannel struct {
	ch  *stm32.DMA_CH_Type
	irq interrupt.Interrupt
}

// DMAConfig DMA配置
type DMAConfig struct {
	Priority      uint8 // 优先级 (0-3)
	Direction     uint8 // 方向: 0=外设到内存, 1=内存到外设
	Increment     bool  // 内存地址递增
	PeriphInc     bool  // 外设地址递增
	DataSize      uint8 // 数据大小: 0=8位, 1=16位, 2=32位
	Mode          uint8 // 模式: 0=正常, 1=循环
	FIFOMode      bool  // FIFO模式
	FIFOThreshold uint8 // FIFO阈值
}

// NewDMAChannel 创建DMA通道
func NewDMAChannel(channel int) *DMAChannel {
	// 使能DMA1时钟
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)

	var ch *stm32.DMA_CH_Type
	var irq interrupt.Interrupt

	switch channel {
	case 1:
		ch = &stm32.DMA1.CH[0]
		irq = interrupt.New(stm32.IRQ_DMA1_Channel1, dma1Channel1Handler)
	case 2:
		ch = &stm32.DMA1.CH[1]
		irq = interrupt.New(stm32.IRQ_DMA1_Channel2, dma1Channel2Handler)
	case 3:
		ch = &stm32.DMA1.CH[2]
		irq = interrupt.New(stm32.IRQ_DMA1_Channel3, dma1Channel3Handler)
	case 4:
		ch = &stm32.DMA1.CH[3]
		irq = interrupt.New(stm32.IRQ_DMA1_Channel4, dma1Channel4Handler)
	case 5:
		ch = &stm32.DMA1.CH[4]
		irq = interrupt.New(stm32.IRQ_DMA1_Channel5, dma1Channel5Handler)
	case 6:
		ch = &stm32.DMA1.CH[5]
		irq = interrupt.New(stm32.IRQ_DMA1_Channel6, dma1Channel6Handler)
	case 7:
		ch = &stm32.DMA1.CH[6]
		irq = interrupt.New(stm32.IRQ_DMA1_Channel7, dma1Channel7Handler)
	default:
		return nil
	}

	return &DMAChannel{
		ch:  ch,
		irq: irq,
	}
}

// Configure 配置DMA通道
func (d *DMAChannel) Configure(config DMAConfig) {
	// 禁用通道
	d.ch.CR.ClearBits(stm32.DMA_CH_CR_EN)

	// 等待通道禁用
	for d.ch.CR.HasBits(stm32.DMA_CH_CR_EN) {
		machine.LED.Set(!machine.LED.Get())
	}

	// 配置控制寄存器
	var cr uint32

	// 方向
	if config.Direction == 1 {
		cr |= stm32.DMA_CH_CR_DIR
	}

	// 循环模式
	if config.Mode == 1 {
		cr |= stm32.DMA_CH_CR_CIRC
	}

	// 内存递增
	if config.Increment {
		cr |= stm32.DMA_CH_CR_MINC
	}

	// 外设递增
	if config.PeriphInc {
		cr |= stm32.DMA_CH_CR_PINC
	}

	// 数据大小
	cr |= (uint32(config.DataSize) << 10) // MSIZE
	cr |= (uint32(config.DataSize) << 8)  // PSIZE

	// 优先级
	cr |= (uint32(config.Priority) << 12)

	// 使能传输完成中断
	cr |= stm32.DMA_CH_CR_TCIE

	d.ch.CR.Set(cr)
}

// Start 启动DMA传输
func (d *DMAChannel) Start(periphAddr, memAddr uintptr, length uint32) {
	// 确保通道已禁用
	d.ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	for d.ch.CR.HasBits(stm32.DMA_CH_CR_EN) {
		machine.LED.Set(!machine.LED.Get())
	}

	// 清除中断标志
	d.ClearFlags()

	// 设置地址
	d.ch.PAR.Set(uint32(periphAddr))
	d.ch.MAR.Set(uint32(memAddr))

	// 设置传输数量
	d.ch.NDTR.Set(length)

	// 使能通道
	d.ch.CR.SetBits(stm32.DMA_CH_CR_EN)
}

// Stop 停止DMA传输
func (d *DMAChannel) Stop() {
	d.ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
}

// ClearFlags 清除中断标志
func (d *DMAChannel) ClearFlags() {
	// 清除所有标志（使用全局中断标志清除）
	switch {
	case d.ch == &stm32.DMA1.CH[0]:
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF1 | stm32.DMA_IFCR_CTCIF1 | stm32.DMA_IFCR_CHTIF1 | stm32.DMA_IFCR_CTEIF1)
	case d.ch == &stm32.DMA1.CH[1]:
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF2 | stm32.DMA_IFCR_CTCIF2 | stm32.DMA_IFCR_CHTIF2 | stm32.DMA_IFCR_CTEIF2)
	case d.ch == &stm32.DMA1.CH[2]:
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF3 | stm32.DMA_IFCR_CTCIF3 | stm32.DMA_IFCR_CHTIF3 | stm32.DMA_IFCR_CTEIF3)
	case d.ch == &stm32.DMA1.CH[3]:
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF4 | stm32.DMA_IFCR_CTCIF4 | stm32.DMA_IFCR_CHTIF4 | stm32.DMA_IFCR_CTEIF4)
	case d.ch == &stm32.DMA1.CH[4]:
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF5 | stm32.DMA_IFCR_CTCIF5 | stm32.DMA_IFCR_CHTIF5 | stm32.DMA_IFCR_CTEIF5)
	case d.ch == &stm32.DMA1.CH[5]:
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF6 | stm32.DMA_IFCR_CTCIF6 | stm32.DMA_IFCR_CHTIF6 | stm32.DMA_IFCR_CTEIF6)
	case d.ch == &stm32.DMA1.CH[6]:
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF7 | stm32.DMA_IFCR_CTCIF7 | stm32.DMA_IFCR_CHTIF7 | stm32.DMA_IFCR_CTEIF7)
	}
}

// EnableIRQ 使能中断
func (d *DMAChannel) EnableIRQ() {
	d.irq.Enable()
}

// DisableIRQ 禁用中断
func (d *DMAChannel) DisableIRQ() {
	d.irq.Disable()
}

// SetCallback 设置回调函数
func (d *DMAChannel) SetCallback(callback func()) {
	// 需要根据通道设置全局回调
	switch d.ch {
	case &stm32.DMA1.CH[0]:
		dma1Channel1Callback = callback
	case &stm32.DMA1.CH[1]:
		dma1Channel2Callback = callback
	case &stm32.DMA1.CH[2]:
		dma1Channel3Callback = callback
	case &stm32.DMA1.CH[3]:
		dma1Channel4Callback = callback
	case &stm32.DMA1.CH[4]:
		dma1Channel5Callback = callback
	case &stm32.DMA1.CH[5]:
		dma1Channel6Callback = callback
	case &stm32.DMA1.CH[6]:
		dma1Channel7Callback = callback
	}
}

// 中断处理函数（需要在具体驱动中实现）
var (
	dma1Channel1Callback func()
	dma1Channel2Callback func()
	dma1Channel3Callback func()
	dma1Channel4Callback func()
	dma1Channel5Callback func()
	dma1Channel6Callback func()
	dma1Channel7Callback func()
)

func dma1Channel1Handler(intr interrupt.Interrupt) {
	// 检查传输完成标志
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF1) {
		if dma1Channel1Callback != nil {
			dma1Channel1Callback()
		}
		// 清除标志
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF1)
	}
}

func dma1Channel2Handler(intr interrupt.Interrupt) {
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF2) {
		if dma1Channel2Callback != nil {
			dma1Channel2Callback()
		}
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF2)
	}
}

func dma1Channel3Handler(intr interrupt.Interrupt) {
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF3) {
		if dma1Channel3Callback != nil {
			dma1Channel3Callback()
		}
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF3)
	}
}

func dma1Channel4Handler(intr interrupt.Interrupt) {
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF4) {
		if dma1Channel4Callback != nil {
			dma1Channel4Callback()
		}
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF4)
	}
}

func dma1Channel5Handler(intr interrupt.Interrupt) {
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF5) {
		if dma1Channel5Callback != nil {
			dma1Channel5Callback()
		}
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF5)
	}
}

func dma1Channel6Handler(intr interrupt.Interrupt) {
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF6) {
		if dma1Channel6Callback != nil {
			dma1Channel6Callback()
		}
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF6)
	}
}

func dma1Channel7Handler(intr interrupt.Interrupt) {
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF7) {
		if dma1Channel7Callback != nil {
			dma1Channel7Callback()
		}
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF7)
	}
}
