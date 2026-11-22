// Package encoder reads motor shaft encoders.
package encoder

import (
	"machine"
	"unsafe"
)

// STM32F103 registers used to put a timer into quadrature encoder mode.
const (
	rccBase    = 0x40021000     // reset and clock control
	rccApb1EnR = rccBase + 0x1C // APB1 peripheral clock enable
	rccApb2EnR = rccBase + 0x18 // APB2 peripheral clock enable

	tim1Base = 0x40012C00
	tim2Base = 0x40000000
	tim3Base = 0x40000400
	tim4Base = 0x40000800
)

// Timer register offsets.
const (
	timCR1   = 0x00 // control register 1
	timSMCR  = 0x08 // slave mode control register
	timCCMR1 = 0x18 // capture/compare mode register 1
	timCCER  = 0x20 // capture/compare enable register
	timCNT   = 0x24 // counter
	timARR   = 0x2C // auto-reload register
)

// HardwareEncoder counts quadrature edges with a timer in encoder mode.
// The timer counts all four edges of the AB pair (4x decoding).
type HardwareEncoder struct {
	timBase   uintptr
	lastCount int16
	total     int32
}

// NewHardwareEncoder configures timer (1-4) as a 4x quadrature decoder for
// the encoder wired to pinA (timer CH1) and pinB (timer CH2). It returns nil
// for an unsupported timer.
func NewHardwareEncoder(timer int, pinA, pinB machine.Pin) *HardwareEncoder {
	pinA.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pinB.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	var base uintptr
	switch timer {
	case 1:
		base = tim1Base
		enableClock(rccApb2EnR, 1<<11) // TIM1EN
	case 2:
		base = tim2Base
		enableClock(rccApb1EnR, 1<<0) // TIM2EN
	case 3:
		base = tim3Base
		enableClock(rccApb1EnR, 1<<1) // TIM3EN
	case 4:
		base = tim4Base
		enableClock(rccApb1EnR, 1<<2) // TIM4EN
	default:
		return nil
	}

	// Reset the timer and set a full-range auto-reload value so the count
	// wraps as late as possible.
	*reg16(base, timCR1) = 0
	*reg16(base, timARR) = 0xFFFF

	// Map TI1 to IC1 and TI2 to IC2, with maximum input filtering.
	*reg16(base, timCCMR1) = 0xF1F1
	// Non-inverted capture on both channels (rising edge).
	*reg16(base, timCCER) = 0x0000
	// Encoder mode 3: count on both edges of both inputs (4x).
	*reg16(base, timSMCR) = 0x0003
	// Start the counter.
	*reg16(base, timCR1) |= 0x0001

	return &HardwareEncoder{
		timBase:   base,
		lastCount: int16(*reg16(base, timCNT)),
	}
}

// Get returns the signed number of counts since the previous Get call,
// correctly handling 16-bit counter wrap-around.
func (e *HardwareEncoder) Get() int32 {
	current := int16(*reg16(e.timBase, timCNT))
	delta := int32(current - e.lastCount)
	e.lastCount = current
	e.total += delta
	return delta
}

// GetTotal returns the signed count accumulated since construction.
func (e *HardwareEncoder) GetTotal() int32 {
	return e.total
}

// enableClock sets mask in the given RCC enable register.
func enableClock(reg uintptr, mask uint32) {
	p := (*uint32)(unsafe.Pointer(reg))
	*p |= mask
}

// reg16 returns the 16-bit timer register at base+offset.
func reg16(base uintptr, offset uintptr) *uint16 {
	return (*uint16)(unsafe.Pointer(base + offset))
}
