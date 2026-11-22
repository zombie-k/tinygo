package control

import "testing"

// Brief Step 1 tests, verbatim.

func TestLineErrorOrders(t *testing.T) {
	left := [5]bool{true, false, false, false, false}
	if e, a := LineError(left, LineTracking1Leftmost); e != -200 || a != 1 {
		t.Fatalf("leftmost %d/%d", e, a)
	}
	if e, _ := LineError(left, LineTracking1Rightmost); e != 200 {
		t.Fatalf("rightmost %d", e)
	}
	right := [5]bool{false, false, false, false, true}
	if e, _ := LineError(right, LineTracking1Leftmost); e != 200 {
		t.Fatalf("right %d", e)
	}
}

func TestLostLineKeepsLastSign(t *testing.T) {
	var st LineState
	// 先看到线在右（+200），再全白
	UpdateLine(&st, [5]bool{false, false, false, false, true}, LineTracking1Leftmost, 0)
	err, active, _ := UpdateLine(&st, [5]bool{}, LineTracking1Leftmost, 10)
	if active || err != 300 {
		t.Fatalf("lost err=%d active=%v", err, active)
	}
}

func TestTrackerTurnSign(t *testing.T) {
	p := NewPID(300, 0, 0, 100000)
	cfg := Config{TrackerKp: 300, TrackerKd: 0}
	if got := TrackerTurn(-200, 50, &p, cfg); got >= 0 {
		t.Fatalf("line-left turn=%d", got)
	}
}

// Additional line/tracker coverage.

func TestLineErrorCenterAverageAndReversed(t *testing.T) {
	center := [5]bool{false, false, true, false, false}
	if e, a := LineError(center, LineTracking1Leftmost); e != 0 || a != 1 {
		t.Fatalf("center %d/%d", e, a)
	}

	two := [5]bool{true, true, false, false, false}
	if e, a := LineError(two, LineTracking1Leftmost); e != -150 || a != 2 {
		t.Fatalf("average %d/%d", e, a)
	}

	right := [5]bool{false, false, false, false, true}
	if e, a := LineError(right, LineTracking1Rightmost); e != -200 || a != 1 {
		t.Fatalf("reversed %d/%d", e, a)
	}

	if e, a := LineError([5]bool{}, LineTracking1Leftmost); e != 0 || a != 0 {
		t.Fatalf("empty %d/%d", e, a)
	}
}

func TestUpdateLineTracksLostTimeAndRecovery(t *testing.T) {
	var st LineState
	center := [5]bool{false, false, true, false, false}
	none := [5]bool{}

	err, active, lost := UpdateLine(&st, center, LineTracking1Leftmost, 100)
	if err != 0 || !active || lost != 0 {
		t.Fatalf("center err=%d active=%v lost=%d", err, active, lost)
	}
	if st.Lost || !st.Active || st.LostSinceMs != 0 {
		t.Fatalf("state=%+v", st)
	}

	err, active, lost = UpdateLine(&st, none, LineTracking1Leftmost, 150)
	if active || err != 0 || lost != 0 {
		t.Fatalf("newly lost err=%d active=%v lost=%d", err, active, lost)
	}
	if !st.Lost || st.LostSinceMs != 150 {
		t.Fatalf("state=%+v", st)
	}

	err, active, lost = UpdateLine(&st, none, LineTracking1Leftmost, 400)
	if active || err != 0 || lost != 250 {
		t.Fatalf("lost err=%d active=%v lost=%d", err, active, lost)
	}

	left := [5]bool{true, false, false, false, false}
	err, active, lost = UpdateLine(&st, left, LineTracking1Leftmost, 500)
	if err != -200 || !active || lost != 0 {
		t.Fatalf("reacquired err=%d active=%v lost=%d", err, active, lost)
	}
	if st.Lost || st.LostSinceMs != 0 || st.LastError != -200 {
		t.Fatalf("state=%+v", st)
	}
}

func TestTrackerTurnClampsToLevelRange(t *testing.T) {
	cfg := Config{}

	p := NewPID(300, 0, 0, 100000)
	if got := TrackerTurn(200, 50, &p, cfg); got != 60 {
		t.Fatalf("level 50 turn=%d", got)
	}

	p.Reset()
	if got := TrackerTurn(200, 10, &p, cfg); got != 30 {
		t.Fatalf("level 10 turn=%d", got)
	}

	p.Reset()
	if got := TrackerTurn(-200, 90, &p, cfg); got != -60 {
		t.Fatalf("level 90 turn=%d", got)
	}

	high := NewPID(2000, 0, 0, 100000)
	if got := TrackerTurn(200, 90, &high, cfg); got != 100 {
		t.Fatalf("saturated turn=%d", got)
	}
}
