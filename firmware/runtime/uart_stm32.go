//go:build stm32 && stm32f103

// 本文件实现 STM32F103 USART1 的非阻塞发包环与单协程 RX 环直抽：
//   - RX：复用 TinyGo machine.UART1 内建的 128B IRQ_USART1 接收环（115200bps 10ms 满速仅 115B），
//     由 10ms 主循环开头直抽送入 protocol.Decoder，彻底取消第 2 协程（直省 4,096 B SRAM）；
//   - TX：采用 128B 环形缓冲 + DMA1_Channel4（STM32F103 硬件固定映射 USART1_TX，受 USART1 TXE 硬件触发）
//     与 DMA1_Ch4 完成中断（IRQ_DMA1_Channel4），不与 machine.UART1 静态绑定的 IRQ_USART1 冲突；
//     主循环入环拷贝 + 启动 DMA 耗时 <5 µs（远小于 20 µs 红线），零忙等、零堆分配、零残帧。
package runtime

import (
	"device/stm32"
	"machine"
	"runtime/interrupt"
	"runtime/volatile"
	"unsafe"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

const (
	dma1Ch4IFCRMask uint32 = 0x0F << 12 // CGIF4 | CTCIF4 | CHTIF4 | CTEIF4（RM0008 bits 12..15）
	dma1Ch4DoneMask uint32 = 0x0A << 12 // 仅判 TCIF4(bit13) | TEIF4(bit15)，避免误把半传输 HTIF4/GIF4 当完成
	usartSRKeepMask uint32 = 0x03FF     // USART_SR 有效位掩码（写 1 保持 rc_w0 位不变，写 0 仅清指定位）
)

var (
	uart1TxRing       UARTTxRing
	uart1TxDMABusy    volatile.Register8
	uart1TxInFlight   int
	uart1TxLastNDTR   uint32
	uart1TxStallTicks uint8
	uart1TxIRQOnce    uint8
	uart1TxIntr       interrupt.Interrupt
)

// InitUART1NonBlocking 在 BootSequence / CalibrateMPU 阻塞日志发完后调用：
// 等待最后一字节物理发出（USART1.SR.TC），干净初始化 DMA1_Channel4 寄存器与中断，并排空残留 RX 字节。
func InitUART1NonBlocking(uart *machine.UART) {
	// 等待同步 uart.Write 的最后一字节从移位寄存器发完，防止切换 DMAT 时截断尾字节。
	for i := 0; i < 100_000 && !stm32.USART1.SR.HasBits(stm32.USART_SR_TC); i++ {
	}

	// 先开 DMA1 时钟并回读屏障，彻底关闭 Ch4/DMAT 并清残留中断标志，再使能 NVIC。
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)
	_ = stm32.RCC.AHBENR.Get()

	stm32.USART1.CR3.ClearBits(stm32.USART_CR3_DMAT)
	ch := &stm32.DMA1.CH[3] // Channel 4（0-indexed）
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	for i := 0; i < 1000 && ch.CR.HasBits(stm32.DMA_CH_CR_EN); i++ {
	}
	stm32.DMA1.IFCR.Set(dma1Ch4IFCRMask)
	uart1TxDMABusy.Set(0)
	uart1TxInFlight = 0
	uart1TxLastNDTR = 0
	uart1TxStallTicks = 0

	if uart1TxIRQOnce == 0 {
		uart1TxIRQOnce = 1
		uart1TxIntr = interrupt.New(stm32.IRQ_DMA1_Channel4, func(interrupt.Interrupt) {
			dma1Channel4ISR()
		})
		// 优先级 0xc8：低于 UART1 RX (0xc0) 与 TIM1 节拍 (0xc1)，高于 OLED I2C DMA (0xd0)。
		uart1TxIntr.SetPriority(0xc8)
		uart1TxIntr.Enable()
	}
	if uart != nil {
		for uart.Buffered() > 0 {
			_, _ = uart.ReadByte()
		}
	}
}

// DrainUART1RX 在单协程主循环中直接排空 USART1 中断 RX 环（单拍最多 128B，覆盖 10ms 满速串口流量），
// 送入 Decoder 并将完整帧压入 Mailbox（满队时仍由 Mailbox 锁存带外急停与溢出告警）。
//
//go:noinline
func DrainUART1RX(uart *machine.UART, dec *protocol.Decoder, mb *protocol.Mailbox) {
	if uart == nil {
		return
	}
	for budget := 0; budget < 128 && uart.Buffered() > 0; budget++ {
		b, err := uart.ReadByte()
		if err != nil {
			break
		}
		if f, ok := dec.Feed(b); ok {
			mb.Push(f)
		}
	}
}

// WriteFrame 将协议帧编码到固定栈缓冲并原子入环非阻塞发出（零堆分配、单拍 <20 µs）。
//
//go:noinline
func WriteFrame(uart *machine.UART, f protocol.Frame) {
	var buf [protocol.MAX_FRAME]byte
	n := protocol.Encode(f, buf[:])
	if n <= 0 {
		return
	}
	if uart == machine.UART1 {
		writeUART1NonBlocking(buf[:n])
		return
	}
	if uart != nil {
		_, _ = uart.Write(buf[:n])
	}
}

// WriteBytesNonBlocking 将任意字节切片（如切换 DMA 后的短启动日志）原子入环非阻塞发出。
func WriteBytesNonBlocking(uart *machine.UART, p []byte) {
	if len(p) == 0 {
		return
	}
	if uart == machine.UART1 {
		writeUART1NonBlocking(p)
		return
	}
	if uart != nil {
		_, _ = uart.Write(p)
	}
}

func writeUART1NonBlocking(p []byte) bool {
	state := interrupt.Disable()
	reapCompletedUART1TXDMALocked()
	ok := uart1TxRing.EnqueueFrame(p)
	if ok && uart1TxDMABusy.Get() == 0 {
		kickUART1TXDMALocked()
	}
	interrupt.Restore(state)
	return ok
}

// ServiceUART1TX 每 10ms 主拍检查 USART1_TX DMA1_Channel4 健康状态：
//   - 正常路径（DMA 已完成或正在推进 CNDTR4）开销 <50 ns；
//   - 若硬件已完成但漏进 ISR，立即回收并续发下一段；
//   - 若 CNDTR4 连续 2 拍（20 ms，远超单字节 87 µs）纹丝不动（异常硬件卡死/丢边沿），
//     立即停 DMA 并用有界 TXE 轮询兜底排空当前块，彻底杜绝串口永久静音。
func ServiceUART1TX() {
	if uart1TxDMABusy.Get() == 0 {
		return
	}
	state := interrupt.Disable()
	if uart1TxDMABusy.Get() == 0 {
		interrupt.Restore(state)
		return
	}
	if reapCompletedUART1TXDMALocked() {
		interrupt.Restore(state)
		return
	}
	ch := &stm32.DMA1.CH[3]
	ndtr := ch.NDTR.Get()
	if ndtr != uart1TxLastNDTR {
		uart1TxLastNDTR = ndtr
		uart1TxStallTicks = 0
		interrupt.Restore(state)
		return
	}
	uart1TxStallTicks++
	if uart1TxStallTicks < 2 {
		interrupt.Restore(state)
		return
	}

	// DMA1_Channel4 连续 >=20ms 未搬动一字节：强制撤下 DMA、在临界区内拷出待发块后恢复中断，
	// 再开中断执行有界 TXE 轮询兜底，既彻底杜绝串口永久静音又不阻塞 RX/TIM1/OLED 中断。
	stm32.USART1.CR3.ClearBits(stm32.USART_CR3_DMAT)
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.DMA1.IFCR.Set(dma1Ch4IFCRMask)

	sent := uart1TxInFlight - int(ndtr)
	if sent > 0 {
		uart1TxRing.Advance(sent)
	}
	uart1TxInFlight = 0
	uart1TxDMABusy.Set(0)
	uart1TxStallTicks = 0

	var tmp [64]byte
	start, length := uart1TxRing.NextChunk()
	if length > len(tmp) {
		length = len(tmp)
	}
	if length > 0 {
		copy(tmp[:length], uart1TxRing.buf[start:start+length])
		uart1TxRing.Advance(length)
	}
	interrupt.Restore(state)

	if length > 0 {
		writeUSART1TXEBounded(tmp[:length])
	}
	state = interrupt.Disable()
	if uart1TxDMABusy.Get() == 0 && uart1TxRing.Pending() > 0 {
		kickUART1TXDMALocked()
	}
	interrupt.Restore(state)
}

func reapCompletedUART1TXDMALocked() bool {
	if uart1TxDMABusy.Get() == 0 {
		return false
	}
	ch := &stm32.DMA1.CH[3]
	if ch.CR.HasBits(stm32.DMA_CH_CR_EN) && ch.NDTR.Get() > 0 && (stm32.DMA1.ISR.Get()&dma1Ch4DoneMask) == 0 {
		return false
	}
	stm32.USART1.CR3.ClearBits(stm32.USART_CR3_DMAT)
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.DMA1.IFCR.Set(dma1Ch4IFCRMask)
	if uart1TxInFlight > 0 {
		rem := int(ch.NDTR.Get())
		sent := uart1TxInFlight - rem
		if sent > 0 {
			uart1TxRing.Advance(sent)
		}
		uart1TxInFlight = 0
	}
	kickUART1TXDMALocked()
	return true
}

func writeUSART1TXEBounded(p []byte) int {
	for i := 0; i < len(p); i++ {
		ok := false
		for spin := 0; spin < 8000; spin++ {
			if stm32.USART1.SR.HasBits(stm32.USART_SR_TXE) {
				ok = true
				break
			}
		}
		if !ok {
			return i
		}
		stm32.USART1.DR.Set(uint32(p[i]))
	}
	return len(p)
}

// kickUART1TXDMALocked 必须在关中断（或 DMA1_Ch4 ISR）内调用，按 ST RM0008 §27.3.13 / HAL 顺序
// 发起下一段连续内存块的 USART1_TX DMA：先清 DMAT -> 配 Ch4 并置 EN=1 -> 清 USART1.SR.TC -> 最后置 DMAT=1。
func kickUART1TXDMALocked() {
	start, length := uart1TxRing.NextChunk()
	if length == 0 {
		uart1TxDMABusy.Set(0)
		uart1TxInFlight = 0
		uart1TxLastNDTR = 0
		uart1TxStallTicks = 0
		stm32.USART1.CR3.ClearBits(stm32.USART_CR3_DMAT)
		return
	}

	uart1TxDMABusy.Set(1)
	uart1TxInFlight = length
	uart1TxLastNDTR = uint32(length)
	uart1TxStallTicks = 0

	stm32.USART1.CR3.ClearBits(stm32.USART_CR3_DMAT)
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)
	_ = stm32.RCC.AHBENR.Get()

	ch := &stm32.DMA1.CH[3] // Channel 4（0-indexed）
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	for i := 0; i < 1000 && ch.CR.HasBits(stm32.DMA_CH_CR_EN); i++ {
	}
	stm32.DMA1.IFCR.Set(dma1Ch4IFCRMask) // 清 Ch4 全部标志位（GIF4/TCIF4/HTIF4/TEIF4）

	ch.PAR.Set(uint32(uintptr(unsafe.Pointer(&stm32.USART1.DR))))
	ch.MAR.Set(uint32(uintptr(unsafe.Pointer(&uart1TxRing.buf[start]))))
	ch.NDTR.Set(uint32(length))

	var cr uint32
	cr |= stm32.DMA_CH_CR_DIR         // Memory -> Peripheral
	cr |= stm32.DMA_CH_CR_MINC        // 内存地址递增
	cr |= 1 << stm32.DMA_CH_CR_PL_Pos // 中等优先级
	cr |= stm32.DMA_CH_CR_TCIE        // 传输完成中断
	cr |= stm32.DMA_CH_CR_TEIE        // 传输错误中断（异常自愈）
	ch.CR.Set(cr)

	// 严格遵循 RM0008 §27.3.13 / ST HAL 时序：
	// 1) 先使能 DMA1_Channel4（EN=1）就绪监听请求；
	// 2) 直接写 USART1.SR 清 TC（非 RMW，绝不误清并行到达的 RXNE）；
	// 3) 最后置位 USART1.CR3.DMAT，在 EN=1 时产生干净的 DMAT&TXE 上升沿触发首字节搬运。
	ch.CR.SetBits(stm32.DMA_CH_CR_EN)
	stm32.USART1.SR.Set(usartSRKeepMask &^ stm32.USART_SR_TC)
	stm32.USART1.CR3.SetBits(stm32.USART_CR3_DMAT)
}

func dma1Channel4ISR() {
	stm32.DMA1.IFCR.Set(dma1Ch4IFCRMask)
	stm32.USART1.CR3.ClearBits(stm32.USART_CR3_DMAT)
	ch := &stm32.DMA1.CH[3]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)

	if uart1TxInFlight > 0 {
		rem := int(ch.NDTR.Get())
		sent := uart1TxInFlight - rem
		if sent > 0 {
			uart1TxRing.Advance(sent)
		} else {
			// TEIF 错误导致 0 字节发出时跳过当前块，避免无限重试死循环。
			uart1TxRing.Advance(uart1TxInFlight)
		}
		uart1TxInFlight = 0
	}
	kickUART1TXDMALocked()
}
