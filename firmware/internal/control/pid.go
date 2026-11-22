package control

// PID is an integer PID controller with anti-windup on the integral term.
// Gains are scaled by 1000 by convention: ComputeError returns an output
// scaled the same way so callers divide by 1000.
type PID struct {
	// PID coefficients (scaled by 1000).
	Kp, Ki, Kd int32

	integral    int32 // accumulated error
	maxIntegral int32 // absolute integral clamp
	prevError   int32 // error from the previous ComputeError call
}

// NewPID builds a PID controller. Gains are scaled by 1000; maxIntegral is the
// absolute anti-windup limit for the accumulated error.
func NewPID(kp, ki, kd, maxIntegral int32) PID {
	return PID{
		Kp:          kp,
		Ki:          ki,
		Kd:          kd,
		maxIntegral: maxIntegral,
	}
}

// SetPID updates the gains and clears the controller's history.
func SetPID(p *PID, kp, ki, kd int32) {
	p.Kp = kp
	p.Ki = ki
	p.Kd = kd
	p.Reset()
}

// Reset clears the integral and previous-error history. It does not change
// the gains.
func (p *PID) Reset() {
	p.integral = 0
	p.prevError = 0
}

// ComputeError runs one PID step on an already-computed error (the caller has
// done target-current, so a positive error yields a positive correction).
// The output is scaled by 1000.
func (p *PID) ComputeError(err int32) int32 {
	p.integral += err
	if p.integral > p.maxIntegral {
		p.integral = p.maxIntegral
	} else if p.integral < -p.maxIntegral {
		p.integral = -p.maxIntegral
	}

	derivative := err - p.prevError
	p.prevError = err

	return p.Kp*err + p.Ki*p.integral + p.Kd*derivative
}
