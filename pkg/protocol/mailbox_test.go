package protocol

import (
	"runtime"
	"sync"
	"testing"
)

// 验证 8 槽容量、严格 FIFO 顺序、第 9 次 Push 失败并锁存 overflow，以及取空后 Pop 返回 false。
func TestMailboxFIFOAndOverflow(t *testing.T) {
	var m Mailbox
	for i := 0; i < 8; i++ {
		if !m.Push(Frame{Seq: uint8(i)}) {
			t.Fatalf("push %d", i)
		}
	}
	if m.Push(Frame{Seq: 99}) || !m.Overflow() {
		t.Fatal("expected overflow")
	}
	for i := 0; i < 8; i++ {
		f, ok := m.Pop()
		if !ok || f.Seq != uint8(i) {
			t.Fatalf("pop %d %+v", i, f)
		}
	}
	if _, ok := m.Pop(); ok {
		t.Fatal("expected empty")
	}
}

// 验证 ClearOverflow 能清除锁存的丢帧标志（锁存语义：读取本身不清除）。
func TestMailboxClearOverflow(t *testing.T) {
	var m Mailbox
	for i := 0; i < 8; i++ {
		if !m.Push(Frame{}) {
			t.Fatalf("push %d", i)
		}
	}
	if m.Push(Frame{}) || !m.Overflow() {
		t.Fatal("expected overflow flag")
	}
	m.ClearOverflow()
	if m.Overflow() {
		t.Fatal("overflow flag not cleared")
	}
}

// TestMailboxConcurrentSPSC 起一个生产者 goroutine 和一个消费者 goroutine，
// 通过 8 槽环传递 1000 帧；消费者校验严格 FIFO（Seq + 高位 Len），任何丢帧、
// 重复或乱序都会失败。配合 -race 可验证 atomic 发布/获取握手。
func TestMailboxConcurrentSPSC(t *testing.T) {
	const n = 1000
	var m Mailbox
	var wg sync.WaitGroup
	wg.Add(2)

	go func() {
		defer wg.Done()
		for i := 0; i < n; i++ {
			f := Frame{Seq: uint8(i), Len: uint8(i >> 8)}
			for !m.Push(f) {
				runtime.Gosched()
			}
		}
	}()

	go func() {
		defer wg.Done()
		for i := 0; i < n; i++ {
			var (
				f  Frame
				ok bool
			)
			for {
				if f, ok = m.Pop(); ok {
					break
				}
				runtime.Gosched()
			}
			if want := uint8(i); f.Seq != want || f.Len != uint8(i>>8) {
				t.Errorf("pop %d: got Seq=%d Len=%d", i, f.Seq, f.Len)
			}
		}
	}()

	wg.Wait()
}

func TestMailboxFullPreservesEmergencyStop(t *testing.T) {
	var m Mailbox
	for i := 0; i < MAILBOX_CAP; i++ {
		if !m.Push(NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, uint8(i), []byte{50, 0})) {
			t.Fatalf("push %d failed", i)
		}
	}
	// 满队后再推急停帧：虽然环形槽位满返回 false，但带外 stopLatched 与 overflow 必须置位。
	stop := NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_STOP, 99, nil)
	if m.Push(stop) {
		t.Fatal("expected Push to return false when full")
	}
	if !m.TakeOverflow() {
		t.Fatal("expected TakeOverflow true")
	}
	if m.TakeOverflow() {
		t.Fatal("expected second TakeOverflow false")
	}
	stopFrame, ok := m.TakeEmergencyStopFrame()
	if !ok || stopFrame.Dev != DEV_SYSTEM || stopFrame.Cmd != CMD_SYSTEM_STOP || stopFrame.Seq != 99 {
		t.Fatalf("expected preserved emergency stop frame (seq=99), got ok=%v frame=%+v", ok, stopFrame)
	}
	if m.TakeEmergencyStop() {
		t.Fatal("expected second TakeEmergencyStop false")
	}
}
