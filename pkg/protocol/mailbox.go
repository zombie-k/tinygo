// 本文件实现解码帧的传输队列：UART 接收 goroutine 作为唯一生产者 Push，
// 控制循环作为唯一消费者 Pop，二者之间不加锁。容量 8 个 Frame 槽，每槽
// 37 字节（5 字节头字段 + 32 字节固定载荷），无堆分配。
// 内存顺序：生产者先写槽位，再 atomic.StoreUint32(head) 发布；消费者先
// atomic.LoadUint32(head) 观察发布，再读槽位；消费完成后 Store(tail) 归还。
// Go 的 atomic Load/Store 顺序一致，强于 acquire/release，足以防止槽位读写
// 越过计数器重排。只允许单生产者单消费者；队列满时丢弃新帧并锁存 overflow。

package protocol

import "sync/atomic"

// MAILBOX_CAP 是环形队列可容纳的帧数。必须为 2 的幂，槽位索引才能用
// counter&(MAILBOX_CAP-1) 取模，替代开销更大的除法。
const MAILBOX_CAP = 8

// Mailbox 是无锁单生产者/单消费者（SPSC）的 Frame 环形队列：UART 接收
// goroutine Push 解码后的帧，主控制循环 Pop。Push 不得阻塞接收，Pop 不得
// 阻塞控制循环。
//
// head 和 tail 是单调递增的 uint32 计数器，不是回绕后的下标；槽位为
// counter&(MAILBOX_CAP-1)。生产者只写 head（且先写槽位再发布 head），消费者
// 只写 tail（且先读槽位再推进 tail），这是标准 SPSC 握手：atomic store
// 发布之前的槽位写入，atomic load 对侧计数器后读取槽位。计数器在 2^32
// 回绕无害：head-tail 按模 2^32 计算，而队列深度永远不超过 8。
//
// 零值是可直接使用的空队列。Push/Pop 不分配、不阻塞；队列满时 Push 置位
// 锁存式 overflow 标志并返回 false。
type Mailbox struct {
	slots       [MAILBOX_CAP]Frame // 固定 8 槽环形帧缓冲，下标由 counter&(MAILBOX_CAP-1) 计算
	head        uint32             // 单调递增生产者计数（仅 Push 写，Pop 只读）
	tail        uint32             // 单调递增消费者计数（仅 Pop 写，Push 只读）
	overflow    uint32             // 满队丢帧锁存标志（0=无溢出，1=发生过满队丢帧）
	stopLatched uint32             // 满队带外急停锁存字：bit16=有效位，bit15..8=原始 Dev，bit7..0=原始 Seq
}

// isEmergencyStop 判定 f 是否为系统急停或底盘急停请求帧，用于满队时走带外 stopLatched 通道保活。
func isEmergencyStop(f Frame) bool {
	return f.Type == TYPE_REQ &&
		((f.Dev == DEV_SYSTEM && f.Cmd == CMD_SYSTEM_STOP) ||
			(f.Dev == DEV_CHASSIS && f.Cmd == CMD_CHASSIS_STOP))
}

// Push 入队 f。队列满（head-tail >= 8）时置位 overflow 并返回 false，新帧
// 被丢弃；但紧急 Stop 帧会同步锁存带外 stopLatched 标志，保证满队也不丢急停。
// 成功则先写槽位、再发布 head，返回 true。仅允许一个 goroutine 调用。
func (m *Mailbox) Push(f Frame) bool {
	head := atomic.LoadUint32(&m.head)
	tail := atomic.LoadUint32(&m.tail)
	// 用差值而不是回绕下标判满：uint32 减法在 2^32 回绕处依然给出正确深度。
	if head-tail >= MAILBOX_CAP {
		atomic.StoreUint32(&m.overflow, 1)
		if isEmergencyStop(f) {
			// 带外锁存同时保留原始 Dev 与 Seq，确保满队急停回包能与上位机请求精确配对。
			packed := (uint32(1) << 16) | (uint32(f.Dev) << 8) | uint32(f.Seq)
			atomic.StoreUint32(&m.stopLatched, packed)
		}
		return false
	}
	// 先写槽位，后发布 head；atomic store 保证消费者看到新 head 时槽位已可见。
	m.slots[head&(MAILBOX_CAP-1)] = f
	atomic.StoreUint32(&m.head, head+1)
	return true
}

// Pop 取出最旧的帧；空队列（tail == head）返回 (Frame{}, false)。成功时先
// 读槽位、再推进 tail，把槽位归还生产者。仅允许一个 goroutine 调用。
func (m *Mailbox) Pop() (Frame, bool) {
	tail := atomic.LoadUint32(&m.tail)
	// 先 load head 再读槽位，与生产者的发布顺序配对。
	if tail == atomic.LoadUint32(&m.head) {
		return Frame{}, false
	}
	f := m.slots[tail&(MAILBOX_CAP-1)]
	atomic.StoreUint32(&m.tail, tail+1)
	return f, true
}

// Overflow 报告自上次数 ClearOverflow 以来是否发生过丢帧（锁存语义，
// 读取不清除）。
func (m *Mailbox) Overflow() bool {
	return atomic.LoadUint32(&m.overflow) != 0
}

// ClearOverflow 清除 overflow 锁存标志，通常由控制循环在处理完丢帧告警后调用。
func (m *Mailbox) ClearOverflow() {
	atomic.StoreUint32(&m.overflow, 0)
}

// TakeOverflow 原子读取并清除 overflow 标志，避免 Check-Then-Clear 竞态。
func (m *Mailbox) TakeOverflow() bool {
	return atomic.SwapUint32(&m.overflow, 0) != 0
}

// TakeEmergencyStop 原子读取并清除满队时锁存的带外急停标志。
func (m *Mailbox) TakeEmergencyStop() bool {
	_, ok := m.TakeEmergencyStopFrame()
	return ok
}

// TakeEmergencyStopFrame 原子读取并清除满队时锁存的带外急停帧（保留原始 Dev 与 Seq）。
func (m *Mailbox) TakeEmergencyStopFrame() (Frame, bool) {
	v := atomic.SwapUint32(&m.stopLatched, 0)
	if v == 0 {
		return Frame{}, false
	}
	dev := uint8((v >> 8) & 0xFF)
	seq := uint8(v & 0xFF)
	cmd := uint8(CMD_SYSTEM_STOP)
	if dev == DEV_CHASSIS {
		cmd = CMD_CHASSIS_STOP
	} else {
		dev = DEV_SYSTEM
	}
	return NewFrame(TYPE_REQ, dev, cmd, seq, nil), true
}
