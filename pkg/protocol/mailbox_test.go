package protocol

import (
	"runtime"
	"sync"
	"testing"
)

func TestMailboxFIFOAndOverflowCount(t *testing.T) {
	var m Mailbox
	for i := 0; i < MAILBOX_CAP; i++ {
		if !m.Push(Frame{Seq: uint8(i)}) {
			t.Fatalf("push %d failed", i)
		}
	}
	if m.Push(Frame{Seq: 99}) || !m.Overflow() || m.OverflowCount() != 1 {
		t.Fatalf("expected overflow=1, got flag=%v count=%d", m.Overflow(), m.OverflowCount())
	}
	if m.Push(Frame{Seq: 100}) || m.OverflowCount() != 2 {
		t.Fatalf("expected overflowCount=2, got %d", m.OverflowCount())
	}
	m.ClearOverflow()
	if m.Overflow() || m.OverflowCount() != 2 {
		t.Fatalf("ClearOverflow must clear flag but preserve cumulative count=2: flag=%v count=%d", m.Overflow(), m.OverflowCount())
	}
	for i := 0; i < MAILBOX_CAP; i++ {
		f, ok := m.Pop()
		if !ok || f.Seq != uint8(i) {
			t.Fatalf("pop %d = (%+v, %v)", i, f, ok)
		}
	}
	if _, ok := m.Pop(); ok {
		t.Fatal("expected empty mailbox")
	}
}

func TestMailboxConcurrentSPSC(t *testing.T) {
	const n = 2000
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
			var f Frame
			var ok bool
			for {
				if f, ok = m.Pop(); ok {
					break
				}
				runtime.Gosched()
			}
			if f.Seq != uint8(i) || f.Len != uint8(i>>8) {
				t.Errorf("pop %d: got Seq=%d Len=%d", i, f.Seq, f.Len)
			}
		}
	}()

	wg.Wait()
}

func TestMailboxFullPreservesEmergencyStop(t *testing.T) {
	var m Mailbox
	for i := 0; i < MAILBOX_CAP; i++ {
		if !m.Push(DriveFrame(uint8(i), 50, 0)) {
			t.Fatalf("push %d failed", i)
		}
	}

	// 系统急停
	if m.Push(StopFrame(99)) {
		t.Fatal("expected Push false when full")
	}
	if !m.TakeOverflow() || m.TakeOverflow() {
		t.Fatal("TakeOverflow latch semantics failed")
	}
	sf, ok := m.TakeEmergencyStopFrame()
	if !ok || sf.Dev != DEV_SYSTEM || sf.Cmd != CMD_SYSTEM_STOP || sf.Seq != 99 {
		t.Fatalf("system stop lost: ok=%v sf=%+v", ok, sf)
	}
	if m.TakeEmergencyStop() {
		t.Fatal("expected second TakeEmergencyStop false")
	}

	// 底盘急停
	if m.Push(NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_STOP, 77, nil)) {
		t.Fatal("expected Push false when full")
	}
	cf, ok := m.TakeEmergencyStopFrame()
	if !ok || cf.Dev != DEV_CHASSIS || cf.Cmd != CMD_CHASSIS_STOP || cf.Seq != 77 {
		t.Fatalf("chassis stop lost: ok=%v cf=%+v", ok, cf)
	}
}
