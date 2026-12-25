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
	"unsafe"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

var (
	uart1TxRing     UARTTxRing
	uart1TxDMABusy  uint8
	uart1TxInFlight int
	uart1TxIRQOnce  uint8
	uart1TxIntr     interrupt.Interrupt
)

// InitUART1NonBlocking 在 BootSequence 阻塞日志发完后调用，初始化 DMA1_Channel4 中断与排空残留 RX 字节。
func InitUART1NonBlocking(uart *machine.UART) {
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

func writeUART1NonBlocking(p []byte) bool {
	state := interrupt.Disable()
	ok := uart1TxRing.EnqueueFrame(p)
	if ok && uart1TxDMABusy == 0 {
		kickUART1TXDMALocked()
	}
	interrupt.Restore(state)
	return ok
}

// kickUART1TXDMALocked 必须在关中断（或 DMA1_Ch4 ISR）内调用，发起下一段连续内存块的 USART1_TX DMA。
func kickUART1TXDMALocked() {
	start, length := uart1TxRing.NextChunk()
	if length == 0 {
		uart1TxDMABusy = 0
		uart1TxInFlight = 0
		stm32.USART1.CR3.ClearBits(stm32.USART_CR3_DMAT)
		return
	}

	uart1TxDMABusy = 1
	uart1TxInFlight = length

	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)
	ch := &stm32.DMA1.CH[3] // Channel 4（0-indexed）
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.DMA1.IFCR.Set(0x0F << 12) // 清 Ch4 全部标志位

	ch.PAR.Set(uint32(uintptr(unsafe.Pointer(&stm32.USART1.DR))))
	ch.MAR.Set(uint32(uintptr(unsafe.Pointer(&uart1TxRing.buf[start]))))
	ch.NDTR.Set(uint32(length))

	var cr uint32
	cr |= stm32.DMA_CH_CR_DIR         // Memory -> Peripheral
	cr |= stm32.DMA_CH_CR_MINC        // 内存地址递增
	cr |= 1 << stm32.DMA_CH_CR_PL_Pos // 中等优先级
	cr |= stm32.DMA_CH_CR_TCIE        // 传输完成中断
	ch.CR.Set(cr)

	stm32.USART1.CR3.SetBits(stm32.USART_CR3_DMAT)
	ch.CR.SetBits(stm32.DMA_CH_CR_EN)
}

func dma1Channel4ISR() {
	stm32.DMA1.IFCR.Set(0x0F << 12)
	ch := &stm32.DMA1.CH[3]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)

	if uart1TxInFlight > 0 {
		uart1TxRing.Advance(uart1TxInFlight)
		uart1TxInFlight = 0
	}
	kickUART1TXDMALocked()
}
