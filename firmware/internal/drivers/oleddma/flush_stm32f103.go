//go:build stm32 && stm32f103

package oleddma

import (
	"device/stm32"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/i2cbus"
	"runtime/interrupt"
	"unsafe"
)

// ---------------------------------------------------------------------------
// 本文件：把「0x40 + 1024 像素」用 DMA1 Ch6 灌进 I2C1->DR。
//
// 为何是 Channel 6？
//   STM32F103 硬件固定映射：I2C1_TX → DMA1 Channel6（寄存器数组下标 5）。
//
// 字节流（逻辑分析仪上看到的）：
//   START → 0x78(地址写) → 0x40 → pix[0] … pix[1023] → STOP
// 前两步（START/地址）由 CPU 写寄存器完成；从 0x40 起由 DMA 自动填 DR。
// ---------------------------------------------------------------------------

var (
	dmaActive *Device
	dmaOnce   uint8
	dmaIntr   interrupt.Interrupt
)

// startDMA：调用方已持 i2cbus 锁，且刚发完窗口命令。
// flushIdx 指向要上屏的那一帧（含 ctrl=0x40）。
func (d *Device) startDMA(flushIdx uint8) bool {
	src := &d.frames[flushIdx]
	src.ctrl = 0x40 // 再写一次防呆：数据流控制字节

	d.busy.Set(1)
	dmaActive = d

	// 打开 DMA1 时钟
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)

	ch := &stm32.DMA1.CH[5] // Channel 6
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)

	// 清 GIF/TCIF/HTIF/TEIF（Ch6 在 IFCR 的 bit20..23）
	stm32.DMA1.IFCR.Set(0x0F << 20)

	// 外设地址 = I2C 数据寄存器；每来一次 TXE，硬件从这里取一字节发出
	ch.PAR.Set(uint32(uintptr(unsafe.Pointer(&stm32.I2C1.DR))))
	// 内存地址 = 帧头 &ctrl，之后连续 1024 像素（Go 结构体字段顺序保证连续）
	ch.MAR.Set(uint32(uintptr(unsafe.Pointer(&src.ctrl))))
	ch.NDTR.Set(uint32(1 + BufLen)) // 1025 = 1×0x40 + 1024×pix

	// CR：内存→外设、内存地址递增、优先级高、传完中断
	var cr uint32
	cr |= stm32.DMA_CH_CR_DIR  // 1 = Memory → Peripheral
	cr |= stm32.DMA_CH_CR_MINC // 每传一字节 MAR++
	cr |= 2 << stm32.DMA_CH_CR_PL_Pos
	cr |= stm32.DMA_CH_CR_TCIE // Transfer Complete IRQ
	ch.CR.Set(cr)

	ensureDMAIRQ()

	// 允许 I2C 在 TXE 时向 DMA 要数
	stm32.I2C1.CR2.SetBits(stm32.I2C_CR2_DMAEN)

	// CPU 完成：START + 7 位地址写 + 等到可以塞数据
	if !i2cStartWrite(uint8(d.addr)) {
		ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
		stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
		d.busy.Set(0)
		return false // 调用方 beginFlush 会 Unlock
	}

	// 开 DMA：此后 DR 空了就自动从 src 搬字节，直到 NDTR=0
	ch.CR.SetBits(stm32.DMA_CH_CR_EN)
	return true
}

func ensureDMAIRQ() {
	if dmaOnce != 0 {
		return
	}
	dmaOnce = 1
	dmaIntr = interrupt.New(stm32.IRQ_DMA1_Channel6, func(interrupt.Interrupt) {
		dma1Channel6ISR()
	})
	dmaIntr.SetPriority(0x40) // 数值含义依 TinyGo/NVIC；显示完成不必最高优
	dmaIntr.Enable()
}

// dma1Channel6ISR：NDTR 减到 0，内存侧传完。
// 此时最后一字节可能还在 I2C 移位寄存器里，所以要等 BTF 再 STOP。
func dma1Channel6ISR() {
	stm32.DMA1.IFCR.Set(0x0F << 20)

	ch := &stm32.DMA1.CH[5]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)

	// BTF = Byte Transfer Finished：DR 与移位器都空，可以安全 STOP
	for i := 0; i < 20000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_BTF) {
			break
		}
	}
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)

	// AbortDMA 可能已经 busy=0 并 Unlock，避免二次 Unlock
	if dmaActive != nil && dmaActive.busy.Get() != 0 {
		dmaActive.busy.Set(0)
		i2cbus.Unlock()
	}
}

// i2cStartWrite：主机写事务的地址阶段（还没发 0x40）。
//
// 状态机（F1 参考手册 I2C 主发送）：
//  1. 等 BUSY=0
//  2. START → 等 SB
//  3. 写 DR = (addr7<<1)|0  → 等 ADDR（或 AF 失败）
//  4. 读 SR1+SR2 清 ADDR
//  5. 等 TXE，表示可以开始塞数据（随后由 DMA 填）
func i2cStartWrite(addr7 uint8) bool {
	for i := 0; i < 50000; i++ {
		if !stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) {
			break
		}
		if i == 49999 {
			return false
		}
	}

	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_START)
	for i := 0; i < 50000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_SB) {
			break
		}
		if i == 49999 {
			return false
		}
	}

	_ = stm32.I2C1.SR1.Get()
	// 地址字节：7 位地址左移，bit0=0 表示写
	stm32.I2C1.DR.Set(uint32(addr7 << 1))

	for i := 0; i < 50000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_AF) {
			// NACK：从机没应答（没接好/地址错）
			stm32.I2C1.SR1.ClearBits(stm32.I2C_SR1_AF)
			stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
			return false
		}
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_ADDR) {
			break
		}
		if i == 49999 {
			return false
		}
	}
	// 软件顺序：读 SR1 再读 SR2，才能清 ADDR
	_ = stm32.I2C1.SR1.Get()
	_ = stm32.I2C1.SR2.Get()

	for i := 0; i < 50000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_TxE) {
			return true
		}
	}
	return false
}
