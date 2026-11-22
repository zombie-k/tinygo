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
	ps2Present := false
	var encL, encR int16
	if hw != nil {
		in = hw.lastInputs
		frame = hw.lastFrame
		ps2Present = hw.ps2Present
		encL, encR = hw.encL, hw.encR
	}

	var buf [64]byte

	line := buf[:0]
	line = append(line, "Arcade "...)
	line = append(line, modeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, armedName(st.Armed)...)
	b.ShowLineBytes(0, line)

	line = buf[:0]
	line = append(line, "D:"...)
	line = appendDistance(line, in)
	line = append(line, " IR:"...)
	line = appendBit(line, in.IRLeft)
	line = append(line, '/')
	line = appendBit(line, in.IRRight)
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

	line = buf[:0]
	line = append(line, "PIDerr:"...)
	line = textfmt.AppendItoa(line, int(st.Line.LastError))
	line = append(line, " A:"...)
	line = appendBit(line, st.Line.Active)
	b.ShowLineBytes(4, line)

	line = buf[:0]
	line = append(line, "Enc L:"...)
	line = textfmt.AppendItoa(line, int(encL))
	line = append(line, " R:"...)
	line = textfmt.AppendItoa(line, int(encR))
	b.ShowLineBytes(5, line)

	line = buf[:0]
	line = append(line, "PS2:"...)
	line = appendBit(line, ps2Present)
	line = append(line, " Link:"...)
	line = appendBit(line, st.Mode == control.ModeLink)
	line = append(line, " FS:"...)
	line = appendBit(line, st.Failsafe)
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
