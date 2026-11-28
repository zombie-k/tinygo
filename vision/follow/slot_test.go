package follow

import "testing"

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
