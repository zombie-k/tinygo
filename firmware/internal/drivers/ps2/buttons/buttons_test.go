package buttons

import "testing"

const (
	selectMask = 0x0001
	crossMask  = 0x4000
	squareMask = 0x8000
)

// TestNoPhantomButtonsBeforeFirstPacket covers the bug where the
// zero-initialized active-low word made every button read as pressed when the
// receiver never answered.
func TestNoPhantomButtonsBeforeFirstPacket(t *testing.T) {
	var s State
	if s.valid {
		t.Fatal("new state must not be valid")
	}
	for _, mask := range []uint16{selectMask, crossMask, squareMask, 0xFFFF} {
		if s.Down(mask) {
			t.Fatalf("Down(%#04x) = true before any valid packet", mask)
		}
		if s.Pressed(mask) {
			t.Fatalf("Pressed(%#04x) = true before any valid packet", mask)
		}
	}
}

func TestDownActiveLow(t *testing.T) {
	var s State
	s.Apply(0xFFFF) // idle
	if s.Down(selectMask) {
		t.Fatal("0xFFFF is the active-low idle word; no button should be down")
	}

	s.Apply(^uint16(crossMask))
	if !s.Down(crossMask) {
		t.Fatal("cleared CROSS bit should read as held")
	}
	if s.Down(squareMask) {
		t.Fatal("cleared CROSS bit must not affect SQUARE")
	}
}

func TestPressedEdges(t *testing.T) {
	var s State
	s.Apply(0xFFFF) // baseline

	s.Apply(^uint16(crossMask))
	if !s.Pressed(crossMask) {
		t.Fatal("press after baseline should report an edge")
	}
	if s.Pressed(squareMask) {
		t.Fatal("CROSS press must not report a SQUARE edge")
	}

	s.Apply(^uint16(crossMask)) // still held
	if s.Pressed(crossMask) {
		t.Fatal("a held button must not repeat a press edge")
	}

	s.Apply(0xFFFF) // release
	if s.Pressed(crossMask) {
		t.Fatal("release must not report a press edge")
	}

	// Press a second button while CROSS is held: only SQUARE is an edge.
	s.Apply(^uint16(crossMask))
	s.Apply(^uint16(crossMask) &^ uint16(squareMask))
	if !s.Pressed(squareMask) {
		t.Fatal("new button press while another is held should report an edge")
	}
	if s.Pressed(crossMask) {
		t.Fatal("held button must not report an edge when another changes")
	}
}

// TestFirstPacketIsBaseline checks that a controller held at connect time is
// reported by Down but produces no press edge.
func TestFirstPacketIsBaseline(t *testing.T) {
	var s State
	s.Apply(^uint16(selectMask))
	if !s.Down(selectMask) {
		t.Fatal("held SELECT should read as down after the first packet")
	}
	if s.Pressed(selectMask) {
		t.Fatal("first packet is the baseline and must not report a press edge")
	}

	s.Apply(0xFFFF) // release
	if s.Down(selectMask) {
		t.Fatal("SELECT should be up after release")
	}
	if s.Pressed(selectMask) {
		t.Fatal("release must not report a press edge")
	}

	s.Apply(^uint16(selectMask)) // press again
	if !s.Pressed(selectMask) {
		t.Fatal("SELECT press after release should report an edge")
	}
}
