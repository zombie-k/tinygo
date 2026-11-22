package main

import (
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// Draw renders the eight-row debug screen into the framebuffer. It never
// touches I2C: hardware.ServiceDisplay owns the page flush schedule. Live
// sensor data comes from the main-loop hardware snapshot.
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

	b.ShowLine(0, "AkeMan "+modeName(st.Mode)+" "+armedName(st.Armed))
	b.ShowLine(1, "D:"+distString(in)+" IR:"+bitString(in.IRLeft)+bitString(in.IRRight)+" Y:"+textfmt.Itoa(int(in.YawCentiDeg/100)))
	b.ShowLine(2, "Thr:"+textfmt.Itoa(int(frame.Throttle))+" Trn:"+textfmt.Itoa(int(frame.Turn)))
	b.ShowLine(3, "Lv:"+textfmt.Itoa(int(st.Level))+" T:"+lineString(in.Line))
	// E is the tracker's last line error; Raw is the PID-corrected turn.
	b.ShowLine(4, "E:"+textfmt.Itoa(int(st.Line.LastError))+" Raw:"+textfmt.Itoa(int(frame.Turn)))
	b.ShowLine(5, "Enc L:"+textfmt.Itoa(int(encL))+" R:"+textfmt.Itoa(int(encR)))
	// I is the latched IMU trust flag (present, healthy and calibrated).
	b.ShowLine(6, "Av:"+avoidName(st.Avoid.Phase)+" P:"+bitString(ps2OK)+" I:"+bitString(in.IMUOK)+" Lk:"+bitString(st.Mode == control.ModeLink))
	b.ShowLine(7, firmwareVersion+" "+reasonName(st.Reason))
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

func bitString(v bool) string {
	if v {
		return "1"
	}
	return "0"
}

// distString shows the sonar distance in millimetres, or "--" while the last
// echo is older than the validity window.
func distString(in control.Inputs) string {
	if !in.SonarValid || in.SonarMM < 0 {
		return "--"
	}
	return textfmt.Itoa(int(in.SonarMM))
}

// lineString renders the five logical line-sensor states left to right.
func lineString(pins [5]bool) string {
	var buf [5]byte
	for i := range pins {
		if pins[i] {
			buf[i] = '1'
		} else {
			buf[i] = '0'
		}
	}
	return string(buf[:])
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
