package mpu6050

import (
	"errors"
	"testing"
	"time"
)

// fakeI2C implements drivers.I2C from canned register data. It records the
// configure write and every burst read.
type fakeI2C struct {
	data   [14]byte // accel X/Y/Z, temperature, gyro X/Y/Z, big-endian
	fail   bool
	reads  int
	writes int
}

func (f *fakeI2C) Tx(addr uint16, w, r []byte) error {
	if addr != address {
		return errors.New("unexpected address")
	}
	if f.fail {
		return errors.New("i2c failure")
	}
	if len(r) == 0 {
		f.writes++
		return nil
	}
	if len(w) != 1 || w[0] != regAccelXout {
		return errors.New("unexpected register")
	}
	f.reads++
	copy(r, f.data[:])
	return nil
}

// setRaw writes a signed 16-bit value at a big-endian offset in the burst.
func setRaw(data *[14]byte, off int, v int16) {
	data[off] = byte(uint16(v) >> 8)
	data[off+1] = byte(uint16(v))
}

// TestFirstUpdateReadsAndSecondIntegrates pins the Task 16 contract: New plus
// one Update is enough to make Healthy true, and the first Update returns the
// freshly read axes without integrating (dt is undefined).
func TestFirstUpdateReadsAndSecondIntegrates(t *testing.T) {
	bus := &fakeI2C{}
	setRaw(&bus.data, 0, 16384) // accel X = 1 g (16384 LSB/g)
	setRaw(&bus.data, 12, 1000) // gyro Z = +1000 LSB
	d, err := New(bus)
	if err != nil {
		t.Fatalf("New: %v", err)
	}
	if d.Healthy() {
		t.Fatal("Healthy must be false after New alone")
	}

	yaw, ax, _, _, _, _, gz := d.Update()
	if !d.Healthy() {
		t.Fatal("Healthy must be true after one successful Update")
	}
	if bus.reads != 1 {
		t.Fatalf("first Update did %d reads, want 1", bus.reads)
	}
	if yaw != 0 || ax != 1000 || gz != 7 {
		t.Fatalf("first Update = yaw %d, ax %d, gz %d; want 0, 1000, 7", yaw, ax, gz)
	}
	if got := d.GetYawCentiDeg(); got != 0 {
		t.Fatalf("first Update must not integrate, yaw = %d centideg", got)
	}

	time.Sleep(20 * time.Millisecond)
	d.Update()
	if bus.reads != 2 {
		t.Fatalf("second Update did %d reads total, want 2", bus.reads)
	}
	if got := d.GetYawCentiDeg(); got <= 0 {
		t.Fatalf("second Update should integrate positive yaw, got %d centideg", got)
	}
}

func TestUpdateFailureClearsHealthyAndZeroesAxes(t *testing.T) {
	bus := &fakeI2C{}
	setRaw(&bus.data, 12, 1000)
	d, err := New(bus)
	if err != nil {
		t.Fatalf("New: %v", err)
	}
	d.Update()
	if !d.Healthy() {
		t.Fatal("expected Healthy after a good read")
	}

	bus.fail = true
	yaw, ax, ay, az, gx, gy, gz := d.Update()
	if d.Healthy() {
		t.Fatal("Healthy must be false after a failed read")
	}
	if yaw != 0 || ax != 0 || ay != 0 || az != 0 || gx != 0 || gy != 0 || gz != 0 {
		t.Fatalf("failed Update returned non-zero values: %d %d %d %d %d %d %d",
			yaw, ax, ay, az, gx, gy, gz)
	}
}

func TestNewReturnsConfigureError(t *testing.T) {
	d, err := New(&fakeI2C{fail: true})
	if err == nil {
		t.Fatal("New should return the configure error")
	}
	if d != nil {
		t.Fatal("New should return a nil device on configure failure")
	}
}
