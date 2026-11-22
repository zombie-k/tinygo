// Package tracking reads a five-channel reflective line sensor.
package tracking

import (
	"machine"

	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// Tracker owns the five line-sensor pins.
//
// Read reports raw pin levels: true means the pin is high. The sensors are
// normally active-low, so the application layer inverts the values (true =
// line detected) before handing them to the control layer.
type Tracker struct {
	pins [5]machine.Pin
}

// NewTracker configures up to five sensor pins as pulled-up inputs.
func NewTracker(pins ...machine.Pin) *Tracker {
	t := &Tracker{}
	for i := 0; i < len(pins) && i < len(t.pins); i++ {
		pins[i].Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		t.pins[i] = pins[i]
	}
	return t
}

// Read returns the raw level of each of the five sensor pins.
func (t *Tracker) Read() [5]bool {
	var raw [5]bool
	for i := range t.pins {
		raw[i] = t.pins[i].Get()
	}
	return raw
}

// GetPinState formats the raw levels for display, e.g. " 1 0 1 0 1".
func (t *Tracker) GetPinState() string {
	state := ""
	for i := range t.pins {
		v := 0
		if t.pins[i].Get() {
			v = 1
		}
		state += " " + textfmt.Itoa(v)
	}
	return state
}
