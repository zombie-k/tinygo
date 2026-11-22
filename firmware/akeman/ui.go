package main

import (
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// Draw renders the eight-row debug screen into the framebuffer. It never
// touches I2C: hardware.ServiceDisplay owns the page flush schedule. Live
// sensor data comes from the main-loop hardware snapshot.
//
// Every row is assembled in a reused 64-byte stack buffer and handed to
// ShowLineBytes, so the 250ms redraw performs no heap allocation (NFR-RES-03):
// no fmt/strconv, no string concatenation and no textfmt.Itoa.
func Draw(b *fb.Buffer, st *control.State) {
	b.Clear()

	var in control.Inputs
	var frame control.DriveFrame
	ps2OK := false
	var encL, encR int16
	if hw != nil {
		in = hw.lastInputs
		frame = hw.lastFrame
		ps2OK = hw.ps2OK
		encL, encR = hw.encL, hw.encR
	}

	var buf [64]byte

	line := buf[:0]
	line = append(line, "AkeMan "...)
	line = append(line, modeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, armedName(st.Armed)...)
	b.ShowLineBytes(0, line)

	line = buf[:0]
	line = append(line, "D:"...)
	line = appendDistance(line, in)
	line = append(line, " IR:"...)
	line = appendBit(line, in.IRLeft)
	line = appendBit(line, in.IRRight)
	line = append(line, " Y:"...)
	line = textfmt.AppendItoa(line, int(in.YawCentiDeg/100))
	b.ShowLineBytes(1, line)

	line = buf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendItoa(line, int(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	b.ShowLineBytes(2, line)

	line = buf[:0]
	line = append(line, "Lv:"...)
	line = textfmt.AppendItoa(line, int(st.Level))
	line = append(line, " T:"...)
	line = appendLine(line, in.Line)
	b.ShowLineBytes(3, line)

	// E is the tracker's last line error; Raw is the PID-corrected turn.
	line = buf[:0]
	line = append(line, "E:"...)
	line = textfmt.AppendItoa(line, int(st.Line.LastError))
	line = append(line, " Raw:"...)
	line = textfmt.AppendItoa(line, int(frame.Turn))
	b.ShowLineBytes(4, line)

	line = buf[:0]
	line = append(line, "Enc L:"...)
	line = textfmt.AppendItoa(line, int(encL))
	line = append(line, " R:"...)
	line = textfmt.AppendItoa(line, int(encR))
	b.ShowLineBytes(5, line)

	// I is the latched IMU trust flag (present, healthy and calibrated).
	line = buf[:0]
	line = append(line, "Av:"...)
	line = append(line, avoidName(st.Avoid.Phase)...)
	line = append(line, " P:"...)
	line = appendBit(line, ps2OK)
	line = append(line, " I:"...)
	line = appendBit(line, in.IMUOK)
	line = append(line, " Lk:"...)
	line = appendBit(line, st.Mode == control.ModeLink)
	b.ShowLineBytes(6, line)

	line = buf[:0]
	line = append(line, firmwareVersion...)
	line = append(line, ' ')
	line = append(line, reasonName(st.Reason)...)
	b.ShowLineBytes(7, line)
}

// appendBit appends "1" or "0" without allocating.
func appendBit(dst []byte, v bool) []byte {
	if v {
		return append(dst, '1')
	}
	return append(dst, '0')
}

// appendDistance appends the sonar distance in millimetres, or "--" while the
// last echo is older than the validity window.
func appendDistance(dst []byte, in control.Inputs) []byte {
	if !in.SonarValid || in.SonarMM < 0 {
		return append(dst, '-', '-')
	}
	return textfmt.AppendItoa(dst, int(in.SonarMM))
}

// appendLine appends the five logical line-sensor states left to right.
func appendLine(dst []byte, pins [5]bool) []byte {
	for _, on := range pins {
		dst = appendBit(dst, on)
	}
	return dst
}

func modeName(m control.Mode) string {
	switch m {
	case control.ModeManual:
		return "MAN"
	case control.ModeTracker:
		return "TRK"
	case control.ModeAuto:
		return "AUTO"
	case control.ModeLink:
		return "LINK"
	default:
		return "?"
	}
}

func armedName(armed bool) string {
	if armed {
		return "ARMED"
	}
	return "DISARMED"
}

// avoidName abbreviates the avoidance FSM phase so it fits beside the link
// and PS2 flags.
func avoidName(p control.AvoidPhase) string {
	switch p {
	case control.AvoidIdle:
		return "Idle"
	case control.AvoidStopping:
		return "Stop"
	case control.AvoidScanSet:
		return "Set"
	case control.AvoidScanSettle:
		return "Stl"
	case control.AvoidScanSample:
		return "Smp"
	case control.AvoidChoose:
		return "Cho"
	case control.AvoidTurn:
		return "Turn"
	case control.AvoidCooldown:
		return "Cool"
	default:
		return "?"
	}
}

func reasonName(r control.FailsafeReason) string {
	switch r {
	case control.FailsafeNone:
		return "None"
	case control.FailsafeDisarmed:
		return "Disarm"
	case control.FailsafePS2Lost:
		return "PS2Lost"
	case control.FailsafeLinkLost:
		return "LinkLost"
	case control.FailsafeModeChange:
		return "ModeChg"
	case control.FailsafeProtocol:
		return "Proto"
	default:
		return "?"
	}
}
