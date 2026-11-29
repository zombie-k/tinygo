package follow

import (
	"sync"
	"testing"
)

func TestSlotKeepsNewest(t *testing.T) {
	var s Slot[int]
	s.Store(1)
	s.Store(2)
	got, ok := s.Load()
	if !ok || got != 2 {
		t.Fatalf("got %d ok %v", got, ok)
	}
}

func TestSlotSeqMonotonic(t *testing.T) {
	var s Slot[int]
	if _, seq, ok := s.LoadSeq(); ok || seq != 0 {
		t.Fatalf("empty slot: seq=%d ok=%v", seq, ok)
	}
	if seq := s.Store(42); seq != 1 {
		t.Fatalf("first store seq=%d, want 1", seq)
	}
	v, seq, ok := s.LoadSeq()
	if !ok || v != 42 || seq != 1 {
		t.Fatalf("got (%d,%d,%v), want (42,1,true)", v, seq, ok)
	}
	if seq := s.Store(99); seq != 2 {
		t.Fatalf("second store seq=%d, want 2", seq)
	}
}

func TestFrameSlotTripleBufferNoRace(t *testing.T) {
	var fs FrameSlot
	if _, seq, ok := fs.Acquire(0); ok || seq != 0 {
		t.Fatalf("empty Acquire: seq=%d ok=%v", seq, ok)
	}

	const frames = 200
	var wg sync.WaitGroup
	wg.Add(1)
	go func() {
		defer wg.Done()
		for i := 1; i <= frames; i++ {
			wb := fs.WriteBuffer()
			if cap(wb.Pix) < 64 {
				wb.Pix = make([]byte, 64)
			}
			wb.W, wb.H, wb.Stride, wb.Ch = 4, 4, 16, 4
			wb.Pix = wb.Pix[:64]
			v := byte(i)
			for j := range wb.Pix {
				wb.Pix[j] = v
			}
			fs.Publish()
		}
	}()

	var lastSeq uint64
	consumed := 0
	for lastSeq < frames {
		frame, seq, ok := fs.Acquire(lastSeq)
		if !ok {
			continue
		}
		if seq <= lastSeq {
			t.Fatalf("non-monotonic seq %d <= %d", seq, lastSeq)
		}
		// 整帧字节必须完全一致，无撕裂/并发覆写。
		first := frame.Pix[0]
		for _, b := range frame.Pix {
			if b != first {
				t.Fatalf("torn frame at seq=%d: got %d vs %d", seq, b, first)
			}
		}
		lastSeq = seq
		consumed++
	}
	wg.Wait()
	if consumed == 0 {
		t.Fatal("consumed 0 frames")
	}
}
