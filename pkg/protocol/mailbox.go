// 本文件实现无锁单生产者/单消费者（SPSC）帧队列 Mailbox：
// 固定 8 槽环形缓冲，零堆分配，带满队带外急停锁存与累计溢出计数。
//
// 内存顺序约束：
//   - 仅允许单生产者调用 Push、单消费者调用 Pop；
//   - Push 先写槽位再 atomic.StoreUint32(&m.head, head+1) 发布；
//   - Pop 先 atomic.LoadUint32(&m.head) 观察发布再读槽位，随后 atomic.StoreUint32(&m.tail, tail+1) 归还；
//   - 满队丢帧时递增 overflowCount 并置位 overflow 锁存位；若被丢帧为紧急 Stop，则同时写入
//     stopLatched 带外字（保留原 Dev 与 Seq），保证满队绝不丢失急停。
package protocol

import "sync/atomic"

// MAILBOX_CAP 为环形槽位数，必须为 2 的幂以便使用按位掩码取模。
const MAILBOX_CAP = 8

// Mailbox 是无锁 SPSC 帧环形队列（零值可用，热路径零分配）。
type Mailbox struct {
	slots         [MAILBOX_CAP]Frame // 固定 8 槽环形帧缓冲
	head          uint32             // 单调递增生产者计数（仅 Push 写）
	tail          uint32             // 单调递增消费者计数（仅 Pop 写）
	overflow      uint32             // 锁存式满队丢帧告警标志（0/1）
	overflowCount uint32             // 累计满队丢帧计数（单调递增，供诊断统计）
	stopLatched   uint32             // 带外急停锁存字：bit16=有效位，bit15..8=Dev，bit7..0=Seq
}

func isEmergencyStop(f Frame) bool {
	return f.Type == TYPE_REQ &&
		((f.Dev == DEV_SYSTEM && f.Cmd == CMD_SYSTEM_STOP) ||
			(f.Dev == DEV_CHASSIS && f.Cmd == CMD_CHASSIS_STOP))
}

// Push 入队 f。队列满时置位 overflow、累加 overflowCount 并返回 false；
// 若 f 为系统/底盘急停帧，则同步写入带外 stopLatched 通道保留原始 Dev 与 Seq。
func (m *Mailbox) Push(f Frame) bool {
	head := atomic.LoadUint32(&m.head)
	tail := atomic.LoadUint32(&m.tail)
	if head-tail >= MAILBOX_CAP {
		atomic.StoreUint32(&m.overflow, 1)
		atomic.AddUint32(&m.overflowCount, 1)
		if isEmergencyStop(f) {
			packed := (uint32(1) << 16) | (uint32(f.Dev) << 8) | uint32(f.Seq)
			atomic.StoreUint32(&m.stopLatched, packed)
		}
		return false
	}
	m.slots[head&(MAILBOX_CAP-1)] = f
	atomic.StoreUint32(&m.head, head+1)
	return true
}

// Pop 取出最旧的帧；队空时返回 (Frame{}, false)。
func (m *Mailbox) Pop() (Frame, bool) {
	tail := atomic.LoadUint32(&m.tail)
	if tail == atomic.LoadUint32(&m.head) {
		return Frame{}, false
	}
	f := m.slots[tail&(MAILBOX_CAP-1)]
	atomic.StoreUint32(&m.tail, tail+1)
	return f, true
}

// Overflow 报告是否发生过未清除的满队丢帧（只读不清除）。
func (m *Mailbox) Overflow() bool {
	return atomic.LoadUint32(&m.overflow) != 0
}

// OverflowCount 返回自启动以来的累计满队丢帧总数。
func (m *Mailbox) OverflowCount() uint32 {
	return atomic.LoadUint32(&m.overflowCount)
}

// ClearOverflow 清除 overflow 锁存告警标志（不清零累计 OverflowCount）。
func (m *Mailbox) ClearOverflow() {
	atomic.StoreUint32(&m.overflow, 0)
}

// TakeOverflow 原子读取并清除 overflow 锁存标志，避免 Check-Then-Clear 竞态。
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
