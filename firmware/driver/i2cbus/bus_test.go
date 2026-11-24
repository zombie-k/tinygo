package i2cbus

import "testing"

func TestTryLockUnlock(t *testing.T) {
	Unlock()
	if Busy() {
		t.Fatal("want idle")
	}
	if !TryLock() {
		t.Fatal("first lock")
	}
	if !Busy() {
		t.Fatal("want busy")
	}
	if TryLock() {
		t.Fatal("second lock should fail")
	}
	Unlock()
	if Busy() {
		t.Fatal("want idle after unlock")
	}
}

func TestRunControlPreempts(t *testing.T) {
	Unlock()
	preempted := false
	SetDisplayPreempt(func() {
		preempted = true
		Unlock()
	})
	defer SetDisplayPreempt(nil)

	if !TryLock() {
		t.Fatal("display lock")
	}
	ran := false
	RunControl(func() { ran = true })
	if !preempted || !ran {
		t.Fatalf("preempted=%v ran=%v", preempted, ran)
	}
	if Busy() {
		t.Fatal("want unlocked after RunControl")
	}
}
