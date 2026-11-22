package main

import (
	"github.com/zombie-k/tinygo/pkg/remote"
	"time"
)

func handlePS2(rt *Runtime, ps2 *remote.PlayStation) {
	if !ps2.ReadGamepad(false, 0) {
		rt.Conn = 0
		rt.resetAvoid()
		stopDrive(rt)
		return
	}

	rt.Conn = 1
	led.Low()

	prev := rt.Mode
	if ps2.Button(remote.PSB_L1) {
		rt.setMode(ModeManual)
	}
	if ps2.Button(remote.PSB_L2) {
		rt.setMode(ModeTracker)
	}
	if ps2.Button(remote.PSB_SQUARE) {
		rt.setMode(ModeAuto)
	}
	if rt.Mode != prev {
		stopDrive(rt)
	}

	if ps2.ButtonPressed(remote.PSB_START) {
		rt.Ready = !rt.Ready
		if !rt.Ready {
			stopDrive(rt)
		}
	}
	if ps2.Button(remote.PSB_SELECT) {
		rt.Ready = false
		stopDrive(rt)
	}

	if ps2.ButtonPressed(remote.PSB_TRIANGLE) {
		rt.Level += 10
		if rt.Level > 90 {
			rt.Level = 90
		}
	}
	if ps2.ButtonPressed(remote.PSB_CROSS) {
		rt.Level -= 10
		if rt.Level < 0 {
			rt.Level = 0
		}
	}
	if ps2.Button(remote.PSB_R1) || ps2.Button(remote.PSB_R2) {
		rt.Level = 0
	}
}

func initJoyStack(ps2 *remote.PlayStation) {
	println("正在寻找手柄...")
	if oled != nil {
		oled.Clear()
		oled.ShowLine(1, "Finding PS2...")
		oled.Flush()
	}
	for retry := 0; retry <= 5; retry++ {
		if ps2.ConfigGamepad(false, true) == 0 {
			println("手柄已连接，类型:", ps2.GetControllerType())
			return
		}
		println("未发现手柄，0.5秒后重试...")
		time.Sleep(500 * time.Millisecond)
	}
	println("未检测到手柄！")
}
