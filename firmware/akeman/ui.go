package main

import (
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/tracking"
	"strconv"
)

func refreshUI(rt *Runtime, tracker *tracking.Tracker) {
	if oled == nil {
		return
	}

	if rt.Dist != -1 {
		hub.UpdateMeasures(rt.Dist, -1, -1, -1)
	}
	// 遥测包构造但不发送（刻意关闭）
	_ = ioctrl.NewTelemetryPacket(hub.Snapshot())

	obs1 := int((rt.Mask >> ioctrl.BitIrFrontLeft) & 1)
	obs2 := int((rt.Mask >> ioctrl.BitIrFrontRight) & 1)

	leftSp := 0
	rightSp := 0
	if encLeft != nil {
		leftSp = int(encLeft.Get())
	}
	if encRight != nil {
		rightSp = int(encRight.Get())
	}

	modeStr := "M:" + tool.Itoa(rt.Mode)
	switch rt.Mode {
	case ModeManual:
		modeStr += " Manual"
	case ModeTracker:
		modeStr += " Track"
	case ModeAuto:
		modeStr += " Auto"
		if rt.AvoidState != avoidNone {
			modeStr += "/Av"
		}
	}

	oled.Clear()
	oled.ShowLine(0, "AkeMan "+modeStr)
	oled.ShowLine(1, "Conn:"+tool.Itoa(rt.Conn)+" Rdy:"+strconv.FormatBool(rt.Ready))
	oled.ShowLine(2, "D:"+strconv.Itoa(int(rt.Dist))+" L:"+strconv.Itoa(obs1)+" R:"+strconv.Itoa(obs2))
	oled.ShowLine(3, "Thr:"+strconv.Itoa(int(rt.Throttle)))
	oled.ShowLine(4, "Trn:"+strconv.Itoa(int(rt.Turn))+" Y:"+strconv.Itoa(int(rt.YawDeg)))
	oled.ShowLine(5, "Lv:"+strconv.Itoa(int(rt.Level))+" T:"+tracker.GetPinState())
	oled.ShowLine(6, "Err:"+strconv.Itoa(int(rt.TrkErr))+" Raw:"+strconv.Itoa(int(rt.TrkRaw)))
	oled.ShowLine(7, "Sp L:"+strconv.Itoa(leftSp)+" R:"+strconv.Itoa(rightSp))
	oled.FlushAsync()
}
