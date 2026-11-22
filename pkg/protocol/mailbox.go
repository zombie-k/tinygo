package protocol

import "sync/atomic"

// mailboxCap is the number of frames the ring can hold. It must be a power
// of two so slot indexing can use a mask.
const mailboxCap = 8

// Mailbox is a lock-free single-producer/single-consumer ring of frames. The
// UART RX goroutine pushes decoded frames into it and the main control loop
// pops them, so Push must never block the receiver and Pop must never block
// the control loop.
//
// head and tail are monotonically increasing counters, not wrapped indices;
// the slot is counter&(mailboxCap-1). The producer only writes head (after
// storing the slot) and the consumer only writes tail (after loading the
// slot), which is the standard SPSC handshake: an atomic store publishes the
// preceding slot write, and an atomic load of the other counter orders the
// slot access. Counters wrapping at 2^32 is harmless because head-tail is
// evaluated modulo 2^32 and the ring never exceeds 8 entries.
//
// The zero value is a ready-to-use empty mailbox. Push and Pop never allocate
// and never block; when the ring is full Push sets the overflow flag worth
// latching and returns false.
type Mailbox struct {
	slots    [mailboxCap]Frame
	head     uint32 // monotonic producer counter
	tail     uint32 // monotonic consumer counter
	overflow uint32 // set to 1 by Push when the ring is full
}

// Push enqueues f. It returns false and latches the overflow flag when the
// ring is full. Only one goroutine may call Push at a time.
func (m *Mailbox) Push(f Frame) bool {
	head := atomic.LoadUint32(&m.head)
	tail := atomic.LoadUint32(&m.tail)
	if head-tail >= mailboxCap {
		atomic.StoreUint32(&m.overflow, 1)
		return false
	}
	m.slots[head&(mailboxCap-1)] = f
	atomic.StoreUint32(&m.head, head+1)
	return true
}

// Pop dequeues the oldest frame. It returns false when the mailbox is empty.
// Only one goroutine may call Pop at a time.
func (m *Mailbox) Pop() (Frame, bool) {
	tail := atomic.LoadUint32(&m.tail)
	if tail == atomic.LoadUint32(&m.head) {
		return Frame{}, false
	}
	f := m.slots[tail&(mailboxCap-1)]
	atomic.StoreUint32(&m.tail, tail+1)
	return f, true
}

// Overflow reports whether a Push has been dropped since the last
// ClearOverflow.
func (m *Mailbox) Overflow() bool {
	return atomic.LoadUint32(&m.overflow) != 0
}

// ClearOverflow resets the overflow flag.
func (m *Mailbox) ClearOverflow() {
	atomic.StoreUint32(&m.overflow, 0)
}
