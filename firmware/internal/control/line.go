package control

// lineWeights maps sensor index 0..4 (left to right) to the tracking error
// contribution used when Tracking1 sits at the leftmost position. Positive is
// to the right: a line seen by a right-hand sensor yields a positive error.
var lineWeights = [5]int32{-200, -100, 0, 100, 200}

// lostLineError is the magnitude used to keep searching in the last known
// direction after the line disappears.
const lostLineError int32 = 300

// LineError converts a five-way sensor sample into a tracking error. pins[i]
// is true when sensor i sees the line (the low-active GPIO inversion belongs to
// the tracking driver), so no inversion happens here. Multiple active sensors
// are averaged; the count is returned so callers can distinguish "line in the
// center" (err 0, active 1) from "no line" (active 0).
func LineError(pins [5]bool, order LineOrder) (err int32, active int) {
	var sum int32
	var count int32
	for i := range pins {
		if !pins[i] {
			continue
		}
		w := lineWeights[i]
		if order == LineTracking1Rightmost {
			w = -w
		}
		sum += w
		count++
	}
	if count == 0 {
		return 0, 0
	}
	return sum / count, int(count)
}

// UpdateLine feeds one sensor sample through the tracker's memory. While the
// line is visible it returns the measured error. After the line is lost it
// keeps the sign of the last error and searches outward by ±lostLineError,
// reporting how long (in milliseconds) the line has been missing so the caller
// can apply LostLinePolicy. A last error of exactly zero has no direction, so
// the lost error stays zero.
func UpdateLine(st *LineState, pins [5]bool, order LineOrder, nowMs int64) (err int32, active bool, lostMs int64) {
	e, n := LineError(pins, order)
	if n > 0 {
		st.LastError = e
		st.Lost = false
		st.LostSinceMs = 0
		st.Active = true
		return e, true, 0
	}

	if !st.Lost {
		st.Lost = true
		st.LostSinceMs = nowMs
	}
	st.Active = false

	switch {
	case st.LastError > 0:
		e = lostLineError
	case st.LastError < 0:
		e = -lostLineError
	default:
		e = 0
	}

	lost := nowMs - st.LostSinceMs
	if lost < 0 {
		lost = 0
	}
	return e, false, lost
}
