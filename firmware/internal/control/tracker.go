package control

// TrackerTurn converts a line error into a steering command. The PID output is
// scaled by 1000 by convention, so it is divided back down before clamping.
// The turn authority grows with speed (level*2) but never drops below 30 so a
// slow car can still recover, and never exceeds the full ±100 range.
func TrackerTurn(err int32, level int16, pid *PID, cfg Config) int16 {
	raw := pid.ComputeError(err) / 1000

	maxTurn := int32(level) * 2
	if maxTurn < 30 {
		maxTurn = 30
	}
	if maxTurn > 100 {
		maxTurn = 100
	}

	if raw > maxTurn {
		raw = maxTurn
	} else if raw < -maxTurn {
		raw = -maxTurn
	}
	return int16(raw)
}
