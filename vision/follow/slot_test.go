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
