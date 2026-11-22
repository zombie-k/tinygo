// Package ps2 drives a PlayStation 1/2 controller over its bidirectional
// serial protocol (an SPI-like link with a dedicated attention line).
//
// The driver splits the protocol into a fast path and a slow path:
// ReadGamepadFast performs exactly one 0x42 frame exchange and returns false
// on a bad packet; it never reconfigures the controller. Reconfigure (and
// ConfigGamepad) run the full handshake and analog-mode configuration and are
// meant for a slow path, e.g. while the car is disarmed.
//
// Reference: https://github.com/madsci1016/Arduino-PS2X
package ps2

import (
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2/buttons"
	"machine"
)

// Controller modes reported in byte 1 of a reply.
const (
	ModeDigital  = 0x41 // digital (green LED) mode, 3 data bytes
	ModeAnalog   = 0x73 // analog (red LED) mode, 9 data bytes
	ModePressure = 0x79 // pressure-sensitive mode, 21 data bytes
)

// PlayStation buttons (digital).
const (
	PSB_SELECT    = 0x0001
	PSB_L3        = 0x0002
	PSB_R3        = 0x0004
	PSB_START     = 0x0008
	PSB_PAD_UP    = 0x0010
	PSB_PAD_RIGHT = 0x0020
	PSB_PAD_DOWN  = 0x0040
	PSB_PAD_LEFT  = 0x0080
	PSB_L2        = 0x0100
	PSB_R2        = 0x0200
	PSB_L1        = 0x0400
	PSB_R1        = 0x0800
	PSB_TRIANGLE  = 0x1000 // green triangle
	PSB_CIRCLE    = 0x2000 // red circle
	PSB_CROSS     = 0x4000 // blue cross (X)
	PSB_SQUARE    = 0x8000 // pink square
)

// PlayStation sticks. These are indexes into the reply buffer and read as
// raw values in 0..255.
const (
	PSS_RX = 5 // right stick X (left/right)
	PSS_RY = 6 // right stick Y (up/down)
	PSS_LX = 7 // left stick X (left/right)
	PSS_LY = 8 // left stick Y (up/down)
)

// PlayStation pressure values. Only valid in ModePressure; each is the force
// (0..255) with which the button is held.
const (
	PS_PAD_RIGHT = 9
	PS_PAD_LEFT  = 10
	PS_PAD_UP    = 11
	PS_PAD_DOWN  = 12
	PS_TRIANGLE  = 13
	PS_CIRCLE    = 14
	PS_CROSS     = 15
	PS_SQUARE    = 16
	PS_L1        = 17
	PS_R1        = 18
	PS_L2        = 19
	PS_R2        = 20
)

// Controller types reported by the 0x45 type query.
const (
	DS2_Unknown    = 0x00
	DS2_DualShock  = 0x01
	DS2_GuitarHero = 0x02
	DS2_DualShock2 = 0x03
)

// Controller commands.
const (
	commandRead         byte = 0x42 // read data
	commandConfig       byte = 0x43 // enter/exit config mode
	commandSetMode      byte = 0x44 // set analog/digital mode
	commandQueryType    byte = 0x45 // query controller type
	commandSetupRumble  byte = 0x4D // set up rumble motors
	commandSetPressures byte = 0x4F // enable pressure reporting
)

// Timing constants in microseconds.
const (
	ctrlClk       = 20
	ctrlClkHigh   = 20
	ctrlByteDelay = 16
)

var (
	enterConfig   = []byte{0x01, commandConfig, 0x00, 0x01, 0x00}
	setMode       = []byte{0x01, commandSetMode, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00}
	setBytesLarge = []byte{0x01, commandSetPressures, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00}
	exitConfig    = []byte{0x01, commandConfig, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
	enableRumble  = []byte{0x01, commandSetupRumble, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}
	typeRead      = []byte{0x01, commandQueryType, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
	readCommand   = [9]byte{0x01, commandRead}
	pressureDummy = [12]byte{}
)

// PlayStation is a PS2 controller connected to four GPIO pins.
type PlayStation struct {
	dat, cmd, att, clk machine.Pin

	ps2data        [21]byte
	btn            buttons.State
	readDelayMs    uint32
	controllerType byte
	lastReadCycle  uint32
	enRumble       bool
	enPressures    bool
}

// NewPlayStation configures the controller pins and waits for the receiver to
// stabilise. The pin order matches the hardware wiring: clock, attention,
// command (MOSI) and data (MISO).
func NewPlayStation(clk, att, cmd, dat machine.Pin) *PlayStation {
	dat.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	cmd.Configure(machine.PinConfig{Mode: machine.PinOutput})
	att.Configure(machine.PinConfig{Mode: machine.PinOutput})
	clk.Configure(machine.PinConfig{Mode: machine.PinOutput})

	p := &PlayStation{
		dat:           dat,
		cmd:           cmd,
		att:           att,
		clk:           clk,
		readDelayMs:   1,
		lastReadCycle: dwt.Get(),
	}

	p.cmd.High()
	p.clk.High()
	p.att.High()

	dwt.DelayUs(10000) // 10 ms for the receiver to settle
	return p
}

// gamepadShiftinout exchanges one byte (SPI mode 3).
func (p *PlayStation) gamepadShiftinout(command byte) byte {
	var res byte
	for i := uint8(0); i < 8; i++ {
		if command&(1<<i) != 0 {
			p.cmd.High()
		} else {
			p.cmd.Low()
		}
		p.clk.Low()
		dwt.DelayUs(ctrlClk)

		if p.dat.Get() {
			res |= 1 << i
		}
		p.clk.High()
		dwt.DelayUs(ctrlClkHigh)
	}
	p.cmd.High()
	dwt.DelayUs(ctrlByteDelay)
	return res
}

// sendCommand sends a complete command packet and waits for the configured
// inter-read delay.
func (p *PlayStation) sendCommand(cmd []byte) {
	p.att.Low()
	dwt.DelayUs(ctrlByteDelay)

	for _, b := range cmd {
		p.gamepadShiftinout(b)
	}

	p.att.High()
	dwt.DelayUs(p.readDelayMs * 1000)
}

// ReadGamepadFast reads one 0x42 packet and reports whether it was valid.
//
// It performs exactly one packet attempt: there are no retries and it never
// calls Reconfigure. A failed read leaves the previous button state intact so
// that a noisy packet cannot inject fake presses; callers that need to recover
// a disconnected controller should call Reconfigure from a slow path (for
// example while disarmed). Until the first valid packet arrives, Button and
// ButtonPressed report nothing pressed.
func (p *PlayStation) ReadGamepadFast() bool {
	now := dwt.Get()
	elapsedUs := dwt.CyclesToMicros(now - p.lastReadCycle)

	// Enforce a minimum gap between packets; the adaptive delay grows when
	// packets are lost and is reset by the configuration path.
	if elapsedUs < p.readDelayMs*1000 {
		dwt.DelayUs(p.readDelayMs*1000 - elapsedUs)
	}

	p.cmd.High()
	p.clk.High()
	p.att.Low()
	dwt.DelayUs(ctrlByteDelay)

	for i := 0; i < 9; i++ {
		p.ps2data[i] = p.gamepadShiftinout(readCommand[i])
	}

	// Pressure mode replies with 12 extra bytes after the 9-byte header.
	if p.ps2data[1] == ModePressure {
		for i := 0; i < 12; i++ {
			p.ps2data[i+9] = p.gamepadShiftinout(pressureDummy[i])
		}
	}

	p.att.High()
	p.lastReadCycle = dwt.Get()

	if p.ps2data[1]&0xF0 != 0x70 {
		if p.readDelayMs < 10 {
			p.readDelayMs++
		}
		return false
	}

	p.btn.Apply(uint16(p.ps2data[4])<<8 | uint16(p.ps2data[3]))
	return true
}

// ConfigGamepad performs the initial handshake and switches the controller to
// analog mode. It returns 0 on success, 1 when no controller answers and 2
// when configuration fails. The pressures/rumble flags select the optional
// pressure-reporting and rumble-mapping setup packets.
func (p *PlayStation) ConfigGamepad(pressures, rumble bool) int {
	p.enPressures = pressures
	p.enRumble = rumble
	return p.configure()
}

// Reconfigure re-runs the handshake and configuration with the modes selected
// by the last ConfigGamepad call. It is intended for a slow path only; the
// fast read path never calls it. Return codes match ConfigGamepad.
func (p *PlayStation) Reconfigure() int {
	return p.configure()
}

func (p *PlayStation) configure() int {
	p.cmd.High()
	p.clk.High()

	// Probe the controller with two reads before reconfiguring it.
	p.ReadGamepadFast()
	p.ReadGamepadFast()

	if p.ps2data[1] != ModeDigital && p.ps2data[1] != 0x42 &&
		p.ps2data[1] != ModeAnalog && p.ps2data[1] != ModePressure {
		return 1
	}

	var temp [9]byte
	p.readDelayMs = 1
	for y := 0; y <= 10; y++ {
		p.sendCommand(enterConfig)
		dwt.DelayUs(ctrlByteDelay)
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(ctrlByteDelay)
		for i := 0; i < 9; i++ {
			temp[i] = p.gamepadShiftinout(typeRead[i])
		}
		p.att.High()

		p.controllerType = temp[3]
		p.sendCommand(setMode)
		if p.enRumble {
			p.sendCommand(enableRumble)
		}
		if p.enPressures {
			p.sendCommand(setBytesLarge)
		}
		p.sendCommand(exitConfig)

		p.ReadGamepadFast()
		if p.ps2data[1]&0xF0 == 0x70 {
			return 0
		}
		if y == 10 {
			return 2
		}
		p.readDelayMs++
	}
	return 2
}

// Button reports whether the given button is currently held. The wire format
// is active-low, so the mask is inverted here. It returns false until the
// first valid packet arrives, so an absent receiver cannot report phantom
// presses from the zero-initialized button state.
func (p *PlayStation) Button(button uint16) bool {
	return p.btn.Down(button)
}

// ButtonPressed reports whether the button went down since the previous
// valid packet. It returns false until the first valid packet arrives; that
// first packet only establishes the edge-detection baseline.
func (p *PlayStation) ButtonPressed(button uint16) bool {
	return p.btn.Pressed(button)
}

// GetStick returns a stick axis normalized to ±90.
//
// The raw axis is a 0..255 value with 128 at centre. The middle dead zone
// (118..138) reads as 0, and the remaining range is mapped linearly:
//
//	stick = (raw - 128) * 90 / 128
//
// The result is 0 when the last packet was not from an analog/pressure-mode
// controller. The hardware layer is responsible for inverting the Y axes so
// that forward is positive.
func (p *PlayStation) GetStick(button byte) int16 {
	// Only analog and pressure modes carry stick data.
	if p.ps2data[1]&0xF0 != 0x70 {
		return 0
	}

	val := p.ps2data[button]
	if val > 118 && val < 138 {
		return 0
	}
	return int16((int(val) - 128) * 90 / 128)
}

// GetControllerType returns the human-readable controller type detected by
// the last configuration handshake.
func (p *PlayStation) GetControllerType() string {
	switch p.controllerType {
	case 0x03:
		return "DualShock2"
	case 0x01:
		return "GuitarHero"
	case 0x0C:
		return "DualShock"
	default:
		return "Unknown"
	}
}
