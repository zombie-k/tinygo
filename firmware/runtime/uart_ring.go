package runtime

// TX_RING_CAP 是 USART1 非阻塞发送环容量（128B，2 的幂便于位掩码取模），
// 可原子容纳 1 拍全部响应 + 1 帧 34B 遥测且单拍入环耗时 <20 µs。
const TX_RING_CAP = 128

// UARTTxRing 是固定 128B 无堆分配环形发送缓冲（供 STM32 DMA1_Channel4 中断与主机单测共用）。
//
// 并发约定：所有写/读索引操作必须在 STM32 关中断临界区内调用（单生产主循环 + 单消费 DMA TC ISR）。
// 帧原子性：EnqueueFrame 在剩余空间不足时整帧丢弃并递增 dropped，绝不写入半截残帧。
type UARTTxRing struct {
	buf     [TX_RING_CAP]byte
	head    uint16 // 单调递增写入游标
	tail    uint16 // 单调递增已发出游标
	dropped uint32 // 环满整帧丢弃计数
}

// Pending 返回当前环中待发送的字节数（0..TX_RING_CAP）。
func (r *UARTTxRing) Pending() int {
	return int(r.head - r.tail)
}

// Free 返回当前环中可用空闲字节数。
func (r *UARTTxRing) Free() int {
	return TX_RING_CAP - r.Pending()
}

// Dropped 返回累计因环满整帧丢弃的帧数。
func (r *UARTTxRing) Dropped() uint32 {
	return r.dropped
}

// EnqueueFrame 原子写入一整帧 p；空间不足时整帧丢弃并返回 false（零残帧撕裂）。
func (r *UARTTxRing) EnqueueFrame(p []byte) bool {
	n := len(p)
	if n == 0 {
		return true
	}
	if n > r.Free() {
		r.dropped++
		return false
	}
	start := int(r.head & (TX_RING_CAP - 1))
	first := TX_RING_CAP - start
	if first > n {
		first = n
	}
	copy(r.buf[start:start+first], p[:first])
	if n > first {
		copy(r.buf[0:n-first], p[first:])
	}
	r.head += uint16(n)
	return true
}

// NextChunk 返回下一段内存连续的待发送区间（start 偏移与 length 字节数），供 DMA1_Channel4 一次性发出；
// 环空时返回 (0, 0)。
func (r *UARTTxRing) NextChunk() (start, length int) {
	pending := r.Pending()
	if pending == 0 {
		return 0, 0
	}
	start = int(r.tail & (TX_RING_CAP - 1))
	length = TX_RING_CAP - start
	if length > pending {
		length = pending
	}
	return start, length
}

// Advance 在 DMA 传输完成后推进 tail（n 夹紧至当前 Pending）。
func (r *UARTTxRing) Advance(n int) {
	pending := r.Pending()
	if n < 0 {
		return
	}
	if n > pending {
		n = pending
	}
	r.tail += uint16(n)
}
