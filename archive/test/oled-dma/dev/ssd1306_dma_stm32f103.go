//go:build stm32 && stm32f103

package dev

import (
	"device/stm32"
	"runtime/interrupt"
	"unsafe"
)

// FlushDMA 使用 I2C1 发送 DMA（DMA1 通道 6）和 DMA 传输完成中断发送整个缓冲区。
// 实现特意保持“简单而不完美”：在 DMA 中断服务函数中，简单等待 BTF 置位后再发送 STOP。
func (d *SSD1306I2C) FlushDMA() {
	if d.busy.Get() {
		return
	}
	d.busy.Set(true)
	d.setActive()

	// 使用阻塞 I2C 设置完整窗口（页 0..7，列 0..127）（实现简单）。
	d.writeCmd(0x21, 0, 127, 0x22, 0, 7)

	// 准备稳定的 DMA 源缓冲区。
	d.txDMA[0] = 0x40
	copy(d.txDMA[1:], d.buf[:])

	// 使能 DMA1 时钟。
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)

	// 配置 DMA1 通道 6（索引 5）用于 I2C1 发送。
	ch := &stm32.DMA1.CH[5]
	ch.SetCR_EN(0)

	// 清除通道 6 的挂起标志：CGIF6/CTCIF6/CHTIF6/CTEIF6。
	// 写入 1 即可清除。
	stm32.DMA1.IFCR.SetBits(0x0F << 20)

	ch.SetPAR(uint32(uintptr(unsafe.Pointer(&stm32.I2C1.DR.Reg))))
	ch.SetMAR(uint32(uintptr(unsafe.Pointer(&d.txDMA[0]))))
	ch.SetNDTR_NDT(uint32(len(d.txDMA)))

	// CR: DIR=1（内存到外设）、MINC=1、PSIZE=8bit、MSIZE=8bit、PL=high、TCIE=1
	// 使用单次模式（不启用循环模式）。
	var cr uint32
	cr |= 1 << 4  // DIR
	cr |= 1 << 7  // MINC
	cr |= 2 << 12 // PL=high
	cr |= 1 << 1  // TCIE
	ch.CR.Set(cr)

	// 只注册并使能一次 DMA 中断。
	dma1Ch6OnceInit()

	// 使能 I2C 的 DMA 请求。
	stm32.I2C1.SetCR2_DMAEN(1)

	// 以主发送模式启动 I2C 写（手动执行最小的寄存器序列）。
	// 这样在 DMA 运行时就不依赖 machine.I2C 的内部实现。
	i2cStartWriteAddr(uint8(d.addr))

	// 启动 DMA。
	ch.SetCR_EN(1)
}

// 非 stm32f103 构建上使用的 FlushDMA 退化实现在 ssd1306_dma_stub.go 中。

var (
	dma1Ch6Intr interrupt.Interrupt
	dma1Ch6Once uint8
)

func dma1Ch6OnceInit() {
	if dma1Ch6Once != 0 {
		return
	}
	dma1Ch6Once = 1
	dma1Ch6Intr = interrupt.New(stm32.IRQ_DMA1_Channel6, func(interrupt.Interrupt) {
		dma1Channel6ISR()
	})
	dma1Ch6Intr.SetPriority(0x40)
	dma1Ch6Intr.Enable()
}

// 我们为中断服务函数保存一个指向“当前活动”显示对象的全局指针。
// 这里只是最小演示，如果需要多块屏幕，可以把它扩展成一个小队列。
var activeDMA *SSD1306I2C

func (d *SSD1306I2C) setActive() { activeDMA = d }

func dma1Channel6ISR() {
	// 清除通道 6 的 TC 标志（以及其他相关标志）。
	stm32.DMA1.IFCR.SetBits(0x0F << 20)

	// 关闭 DMA 通道并禁用 DMA 请求。
	ch := &stm32.DMA1.CH[5]
	ch.SetCR_EN(0)
	stm32.I2C1.SetCR2_DMAEN(0)

	// 等待最后一个字节移出再发送 STOP。
	// 循环限制上界；在实际运行中应该很快完成。
	for i := 0; i < 20000; i++ {
		if stm32.I2C1.GetSR1_BTF() != 0 {
			break
		}
	}
	stm32.I2C1.SetCR1_STOP(1)

	if activeDMA != nil {
		activeDMA.busy.Set(false)
	}
}

func i2cStartWriteAddr(addr7 uint8) {
	// 等待总线空闲（有上界的等待）。
	for i := 0; i < 20000; i++ {
		if stm32.I2C1.GetSR2_BUSY() == 0 {
			break
		}
	}

	// 产生 START 信号。
	stm32.I2C1.SetCR1_START(1)
	for stm32.I2C1.GetSR1_SB() == 0 {
	}
	// 先读 SR1，然后往 DR 写入地址以清除 SB。
	_ = stm32.I2C1.SR1.Get()
	stm32.I2C1.DR.Set(uint32(addr7<<1) | 0) // write

	// 等待 ADDR 置位，再通过读 SR1+SR2 清除。
	for stm32.I2C1.GetSR1_ADDR() == 0 {
	}
	_ = stm32.I2C1.SR1.Get()
	_ = stm32.I2C1.SR2.Get()

	// 确保 DMA 可以往 DR 送数据（很快会有 TXE 置位）。
	for stm32.I2C1.GetSR1_TxE() == 0 {
	}

	// 调用方已经为中断完成处理设置好了当前活动的显示指针。
}
