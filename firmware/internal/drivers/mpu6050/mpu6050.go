// Package mpu6050 drives the MPU6050 accelerometer and gyroscope over I²C and
// integrates the selected gyro axis into a yaw angle.
//
// The driver is all-integer and has no calibration output: call Calibrate once
// while the car is standing still, then call Update periodically. The yaw
// accumulator is int64, so long sessions cannot overflow it; GetYawCentiDeg
// exposes the angle in 0.01° units for control loops.
//
// Healthy reports whether the most recent sensor read succeeded (or whether
// Calibrate obtained at least one good sample). A successful Configure write
// in New is not enough on its own, but Update always performs a read: the
// first successful Update after New makes Healthy true.
package mpu6050

import (
	"time"

	"tinygo.org/x/drivers"
)

// I²C address of the device.
const address uint16 = 0x68

// MPU6050 registers used by this driver.
const (
	regPWRMgmt1   = 0x6B // power management 1
	regAccelXout  = 0x3B // first accelerometer data byte (14 bytes to gyro Z)
	clockInternal = 0x00
)

// CalibrateGyroSamples is the number of still samples averaged into the gyro
// zero offsets by Calibrate.
const CalibrateGyroSamples = 256

// GyroDeadzoneDefault filters tiny angular rates during integration.
// The unit is µ°/s: 1.5 °/s = 1,500,000.
const GyroDeadzoneDefault int32 = 1500000

// Yaw integration axis: Z for a flat board, Y for a vertically mounted board.
const (
	YawAxisZ = 0
	YawAxisY = 1
)

// Dev is an MPU6050 connected to an I²C bus.
type Dev struct {
	bus     drivers.I2C
	address uint16

	gyroX0 int32 // gyro X zero offset, µ°/s
	gyroY0 int32 // gyro Y zero offset, µ°/s
	gyroZ0 int32 // gyro Z zero offset, µ°/s

	// yawAccumulator is in (m°/s)*ms, i.e. 1e-6 °. int64 avoids the overflow
	// the legacy int32 accumulator hit after only a few full rotations.
	yawAccumulator int64
	lastTime       time.Time

	gyroDeadzone int32 // µ°/s; 0 disables the filter

	yawAxis uint8 // YawAxisZ or YawAxisY
	yawSign int32 // 1 or -1

	healthy bool // last sensor read or calibration succeeded
}

// New creates the device and writes the initial configuration. It returns the
// Configure error so callers can continue without an IMU when none is fitted.
func New(bus drivers.I2C) (*Dev, error) {
	d := &Dev{
		bus:          bus,
		address:      address,
		gyroDeadzone: GyroDeadzoneDefault,
		yawAxis:      YawAxisZ,
		yawSign:      1,
	}
	if err := d.configure(); err != nil {
		return nil, err
	}
	return d, nil
}

// configure selects the internal 8 MHz oscillator and wakes the device.
func (d *Dev) configure() error {
	return d.bus.Tx(d.address, []byte{regPWRMgmt1, clockInternal}, nil)
}

// sample is one coherent burst read of acceleration and rotation.
// Acceleration is in µg, rotation in µ°/s.
type sample struct {
	ax, ay, az int32
	gx, gy, gz int32
}

// readSample reads all six axes in one I²C transaction and updates Healthy.
func (d *Dev) readSample() (sample, error) {
	var s sample
	var buf [14]byte // accel X/Y/Z, temperature, gyro X/Y/Z
	if err := d.bus.Tx(d.address, []byte{regAccelXout}, buf[:]); err != nil {
		d.healthy = false
		return s, err
	}
	d.healthy = true

	s.ax = int32(be16(buf[0], buf[1])) * 15625 / 256
	s.ay = int32(be16(buf[2], buf[3])) * 15625 / 256
	s.az = int32(be16(buf[4], buf[5])) * 15625 / 256
	s.gx = int32(be16(buf[8], buf[9])) * 15625 / 2048 * 1000
	s.gy = int32(be16(buf[10], buf[11])) * 15625 / 2048 * 1000
	s.gz = int32(be16(buf[12], buf[13])) * 15625 / 2048 * 1000
	return s, nil
}

// be16 combines a big-endian register pair into a signed 16-bit value.
func be16(hi, lo byte) int16 {
	return int16(uint16(hi)<<8 | uint16(lo))
}

// SetYawAxis selects the gyro axis and sign used for yaw integration.
// A flat board uses YawAxisZ; a vertically mounted board usually uses
// YawAxisY with sign -1 when the turn direction is reversed.
func (d *Dev) SetYawAxis(axis uint8, sign int32) {
	if axis == YawAxisY {
		d.yawAxis = YawAxisY
	} else {
		d.yawAxis = YawAxisZ
	}
	if sign < 0 {
		d.yawSign = -1
	} else {
		d.yawSign = 1
	}
}

// Calibrate averages still gyro samples into the zero offsets and clears the
// yaw accumulator. The car must not move while it runs. Failed samples are
// skipped; Healthy stays false if none succeed. It prints nothing.
func (d *Dev) Calibrate() {
	var sumX, sumY, sumZ int64
	var n int64
	for i := 0; i < CalibrateGyroSamples; i++ {
		s, err := d.readSample()
		if err != nil {
			continue
		}
		sumX += int64(s.gx)
		sumY += int64(s.gy)
		sumZ += int64(s.gz)
		n++
	}
	if n == 0 {
		d.healthy = false
		return
	}

	d.gyroX0 = int32(sumX / n)
	d.gyroY0 = int32(sumY / n)
	d.gyroZ0 = int32(sumZ / n)
	d.yawAccumulator = 0
	d.lastTime = time.Now() // avoid a huge dt on the first Update
	d.healthy = true
}

// Update integrates one yaw step and returns the current yaw in degrees
// together with acceleration in mg and rotation in °/s.
//
// The first call after New (or after a failed Calibrate) reads the sensor
// once but integrates nothing, because there is no previous sample to form a
// time step; it still returns the freshly read axes and sets Healthy on
// success. Every later call integrates over the elapsed time. A failed read
// leaves the yaw unchanged, returns zeros for the axes and sets Healthy to
// false.
func (d *Dev) Update() (yawDeg, ax, ay, az, gx, gy, gz int32) {
	now := time.Now()

	// dt stays 0 when there is no integration baseline (first sample) or when
	// called twice within the same millisecond; the sample is still read so
	// Healthy and the returned axes reflect the sensor.
	var dt int64
	if d.lastTime.IsZero() {
		d.lastTime = now
	} else {
		dt = now.Sub(d.lastTime).Milliseconds()
		// Bound the step so a stalled main loop cannot integrate stale
		// samples for an unbounded amount of time.
		const maxDtMs int64 = 2000
		if dt > maxDtMs {
			dt = maxDtMs
		}
		if dt > 0 {
			d.lastTime = now
		}
	}

	s, err := d.readSample()
	if err != nil {
		return d.yawDegrees(), 0, 0, 0, 0, 0, 0
	}

	rotX := s.gx - d.gyroX0
	rotY := s.gy - d.gyroY0
	rotZ := s.gz - d.gyroZ0

	rot := rotZ
	if d.yawAxis == YawAxisY {
		rot = rotY
	}
	if d.gyroDeadzone > 0 && rot > -d.gyroDeadzone && rot < d.gyroDeadzone {
		rot = 0
	}

	if dt > 0 {
		// Increment = (rot / 1000) * sign * dt in (m°/s)*ms; int64 throughout.
		d.yawAccumulator += int64(rot) * int64(d.yawSign) / 1000 * dt
	}

	return d.yawDegrees(),
		s.ax / 1000,
		s.ay / 1000,
		s.az / 1000,
		rotX / 1_000_000,
		rotY / 1_000_000,
		rotZ / 1_000_000
}

// yawDegrees returns the integrated yaw in whole degrees.
func (d *Dev) yawDegrees() int32 {
	return int32(d.yawAccumulator / 1_000_000)
}

// GetYawCentiDeg returns the integrated yaw in 0.01° units (9000 = 90.00°),
// which is the unit used by the avoidance controller.
func (d *Dev) GetYawCentiDeg() int32 {
	return int32(d.yawAccumulator / 10_000)
}

// ResetYaw clears the integrated yaw angle.
func (d *Dev) ResetYaw() {
	d.yawAccumulator = 0
}

// Healthy reports whether the last sensor read or the calibration succeeded.
func (d *Dev) Healthy() bool {
	return d.healthy
}
