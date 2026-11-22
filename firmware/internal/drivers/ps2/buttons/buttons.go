// Package buttons decodes the active-low button word of a PlayStation
// controller reply and tracks press edges.
//
// The wire format is active-low: a cleared bit means the button is held, so a
// zero-initialized word would read as "everything pressed". State therefore
// reports nothing pressed until the first valid packet, and treats that first
// packet as the edge-detection baseline so a button that is already held at
// connect time cannot produce a phantom press.
package buttons

// State tracks the current and previous raw active-low button words.
type State struct {
	current uint16
	last    uint16
	valid   bool
}

// Apply records the raw active-low button word of a valid packet.
func (s *State) Apply(raw uint16) {
	if !s.valid {
		// First valid packet: store it as both current and previous so it
		// becomes the baseline and yields no press edges.
		s.current = raw
		s.last = raw
		s.valid = true
		return
	}
	s.last = s.current
	s.current = raw
}

// Down reports whether mask is currently held. It is false until the first
// valid packet has been applied.
func (s *State) Down(mask uint16) bool {
	if !s.valid {
		return false
	}
	return ^s.current&mask != 0
}

// Pressed reports whether mask went down since the previous valid packet.
// The first packet only establishes the baseline, so it never reports a
// press.
func (s *State) Pressed(mask uint16) bool {
	if !s.valid {
		return false
	}
	return (s.last^s.current)&mask != 0 && ^s.current&mask != 0
}
