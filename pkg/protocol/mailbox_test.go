package protocol

import (
	"runtime"
	"sync"
	"testing"
)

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

// TestMailboxConcurrentSPSC runs one goroutine as producer and one as
// consumer, transferring 1000 frames through the 8-slot ring. The consumer
// validates strict FIFO order, so any lost, duplicated, or reordered frame
// fails the test. Run with -race to check the atomic handshake.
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
