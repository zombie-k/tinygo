//go:build tinygo

package oled

import (
	"device/stm32"
	"machine"
	"time"
	"unsafe"
)

// 本文件实现 STM32F103 + I2C1_TX / DMA1_Channel6 的整帧非阻塞刷新。
//
// 时序（DMA 路径）：
//
//	CPU: START → SB → 地址 → ADDR
//	DMA: stage[0:] 1025 字节 → I2C1_DR（首个字节 0x40，随后 1024 像素）
//	CPU: 轮询 DMA_ISR.TCIF6 → 等 I2C_SR1.BTF → STOP → 清 busy
//
// 为什么不用 DMA 中断：TinyGo 运行时/其它外设在 IRQ 共享上更复杂；主循环
// 每 10ms 调 Busy() 轮询一次，23ms 的整帧传输最多跨 2~3 个 tick 完成。
// 安全边界：启动/收尾都有循环上限；超时会关闭 DMA、发 STOP、置 dmaOK=false，
// 后续 Flush 回退阻塞 I²C，绝不无限等待。

// DMA_CHANNEL=5 对应 DMA1_Channel6（数组下标从 0 起）。
const DMA_CHANNEL = 5

// WAIT_LIMIT 是寄存器轮询上限：72MHz 下约数万次循环，足以覆盖 23ms 传输，
// 又不会在总线拉死时永久阻塞。
const WAIT_LIMIT = 200000

// dmaState 保存 DMA 后端需要的硬件句柄。缓冲区在 Device 的 stage 中。
type dmaState struct {
	i2c *machine.I2C
}

// initDMA 打开 DMA1 时钟并配置 Channel6 的外设地址与传输属性。
// 只支持 I2C1（PB6/PB7）；其它 I²C 返回 false，Flush 回退阻塞。
func (d *Device) initDMA() bool {
	p, ok := d.i2c.(*machine.I2C)
	if !ok || p != machine.I2C1 {
		return false
	}

	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)
	ch := &stm32.DMA1.CH[DMA_CHANNEL]
	ch.PAR.Set(uint32(uintptr(unsafe.Pointer(&stm32.I2C1.DR))))
	// DIR=1（内存→外设）、MINC=1（内存地址递增）、PL=2（高优先级）；
	// 不开 TCIE，完成状态由 Busy() 轮询 ISR。
	ch.CR.Set(stm32.DMA_CH_CR_DIR |
		stm32.DMA_CH_CR_MINC |
		(2 << stm32.DMA_CH_CR_PL_Pos))
	d.dma = &dmaState{i2c: p}
	return true
}

// startDMA 启动一次整帧非阻塞传输，成功返回 true 并置 busy=true。
// 失败时清理 DMA/STOP，让 Flush 走阻塞回退。
func (d *Device) startDMA() bool {
	if d.dma == nil {
		return false
	}
	if !waitI2CIdle() {
		return false
	}

	ch := &stm32.DMA1.CH[DMA_CHANNEL]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF6)

	// 整帧都由 DMA 发送：stage[0]=0x40 数据控制字节，随后 1024 字节显存。
	// 不再由 CPU 先写 DR，避免 DMAEN 与 TXE 的时序竞争导致丢请求。
	ch.MAR.Set(uint32(uintptr(unsafe.Pointer(&d.stage[0]))))
	ch.NDTR.Set(uint32(FRAME_LEN))
	ch.CR.Set(stm32.DMA_CH_CR_DIR |
		stm32.DMA_CH_CR_MINC |
		(2 << stm32.DMA_CH_CR_PL_Pos))

	d.busy = true
	d.busyStart = time.Now().UnixNano()
	// 先把 DMAEN 打开：地址阶段结束后 TXE 一旦置位，DMA 请求不会丢。
	stm32.I2C1.CR2.SetBits(stm32.I2C_CR2_DMAEN)
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_START)
	if !waitSR1(stm32.I2C_SR1_SB) {
		d.abortDMA()
		return false
	}
	stm32.I2C1.DR.Set(uint32(d.addr << 1))
	// 等 ADDR 或 NACK；只等 ADDR 会在从机缺失时白等满超时。
	addrOK := false
	for i := 0; i < WAIT_LIMIT; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_AF) {
			stm32.I2C1.SR1.ClearBits(stm32.I2C_SR1_AF)
			d.abortDMA()
			return false
		}
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_ADDR) {
			addrOK = true
			break
		}
	}
	if !addrOK {
		d.abortDMA()
		return false
	}
	// ADDR 必须按 SR1→SR2 顺序读，单读 SR2 不会清标志；随后等 TXE。
	_ = stm32.I2C1.SR1.Get()
	_ = stm32.I2C1.SR2.Get()
	if !waitSR1(stm32.I2C_SR1_TxE) {
		d.abortDMA()
		return false
	}

	// TXE 已置位，开通道后第一个 DMA 请求立即写入 0x40。
	ch.CR.SetBits(stm32.DMA_CH_CR_EN)
	return true
}

// pollDMA 检查 DMA 是否完成：完成返回 true 并收尾；仍在传输返回 false。
// TC 超时或 BTF 超时会 abort 并把 dmaOK 置 false，避免下次继续用坏通道。
func (d *Device) pollDMA() bool {
	if !d.busy {
		return true
	}
	if !stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF6) {
		// 不在这里用死循环等 TC：Busy() 每个 tick 调一次，让主循环保持响应。
		return false
	}

	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF6)
	ch := &stm32.DMA1.CH[DMA_CHANNEL]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)

	// TC 后最后一个字节可能仍在移位；等 BTF 再发 STOP，否则会截断末字节。
	if !waitSR1(stm32.I2C_SR1_BTF) {
		d.abortDMA()
		return true
	}
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
	d.busy = false
	d.busyStart = 0
	return true
}

// abortDMA 在启动/收尾失败时强制关闭通道、清 DMAEN 并发 STOP，然后标记
// DMA 后端不可用，后续 Flush 回退阻塞。
func (d *Device) abortDMA() {
	ch := &stm32.DMA1.CH[DMA_CHANNEL]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
	d.busy = false
	d.busyStart = 0
	d.dmaOK = false
}

// waitI2CIdle 等待 I2C 总线空闲（BUSY=0），超时返回 false。
func waitI2CIdle() bool {
	for i := 0; i < WAIT_LIMIT; i++ {
		if !stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) {
			return true
		}
	}
	return false
}

// waitSR1 轮询 I2C1_SR1 的指定位，超时返回 false。
func waitSR1(bit uint32) bool {
	for i := 0; i < WAIT_LIMIT; i++ {
		if stm32.I2C1.SR1.HasBits(bit) {
			return true
		}
	}
	return false
}
