//go:build tinygo

// 本文件实现统一的 PS2 单状态机（ps2Offline <-> ps2Online）与单拍边沿键位采样；
// 离线探测采用指数退避，并在调用阻塞式 ConfigGamepad 前后主动喂狗防触发 IWDG。
package runtime

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
)

type ps2LinkState uint8

const (
	ps2Offline ps2LinkState = iota
	ps2Online
)

// PS2Runner 统一管理 PS2 握手、50ms 非阻塞快读、单拍边沿脉冲与离线指数退避重连。
type PS2Runner struct {
	Pad          *ps2.PlayStation
	state        ps2LinkState
	ok           bool
	failCount    uint8
	Buttons      uint16
	Pressed      uint16
	LX, LY       int16 // LY/RY 已取反归一化为前推为正
	RX, RY       int16
	lastProbeMs  uint32
	hasProbeMs   bool
	recoverShift uint8
}

// Configure 开机首次握手，失败不致命（保持 ps2Offline 等待 Recover）。
func (r *PS2Runner) Configure() {
	if r.Pad != nil && r.Pad.ConfigGamepad(false, false) == 0 {
		r.state = ps2Online
	}
}

// Online 返回最近一次快读是否有效。
func (r *PS2Runner) Online() bool {
	return r.ok
}

func (r *PS2Runner) clearInputs() {
	r.Buttons, r.Pressed = 0, 0
	r.LX, r.LY, r.RX, r.RY = 0, 0, 0, 0
}

// ClearEdges 在每个 10ms 拍开头清零边沿脉冲，保证 Pressed 严格为单拍脉冲。
func (r *PS2Runner) ClearEdges() {
	r.Pressed = 0
}

// ReadFast 在 50ms 拍执行单次非阻塞 0x42 快读；离线时直接跳过，避免重配拖垮实时拍。
func (r *PS2Runner) ReadFast(failLimit uint8) {
	if r.Pad == nil || r.state != ps2Online {
		r.ok = false
		r.clearInputs()
		return
	}
	if !r.Pad.ReadGamepadFast() {
		r.ok = false
		if r.failCount < failLimit {
			r.failCount++
		}
		if r.failCount >= failLimit {
			r.state = ps2Offline
			r.Pad.Reset()
			r.clearInputs()
		}
		return
	}
	r.ok = true
	r.failCount = 0

	r.Buttons = 0
	r.Pressed = 0
	for _, mask := range control.AllPS2Buttons {
		if r.Pad.Down(mask) {
			r.Buttons |= mask
		}
		if r.Pad.Pressed(mask) {
			r.Pressed |= mask
		}
	}
	r.RX = r.Pad.GetStick(ps2.PSS_RX)
	r.RY = -r.Pad.GetStick(ps2.PSS_RY)
	r.LX = r.Pad.GetStick(ps2.PSS_LX)
	r.LY = -r.Pad.GetStick(ps2.PSS_LY)
}

// Recover 仅在离线、未武装且非 Offboard 时以指数退避（1s -> 2s -> 4s -> 8s）探测并重配接收机。
// 重配前后均主动喂狗，避免不可改的 ConfigGamepad 最坏忙等触发 IWDG 复位。
func (r *PS2Runner) Recover(nowMs, baseIntervalMs uint32, mode control.Mode, armed bool) {
	if armed || mode == control.MODE_OFFBOARD || r.state == ps2Online || r.Pad == nil {
		return
	}
	waitMs := baseIntervalMs << r.recoverShift
	if r.hasProbeMs && nowMs-r.lastProbeMs < waitMs {
		return
	}
	r.lastProbeMs = nowMs
	r.hasProbeMs = true

	if !r.Pad.Probe() {
		return
	}
	board.FeedWatchdog()
	res := r.Pad.Reconfigure()
	board.FeedWatchdog()
	if res == 0 {
		r.state = ps2Online
		r.ok = false
		r.failCount = 0
		r.recoverShift = 0
		r.Pad.Reset()
		r.clearInputs()
		return
	}
	if r.recoverShift < 3 {
		r.recoverShift++
	}
}

// Input 构造送入 control.UpdateWithCaps 的 PS2Input 快照。
func (r *PS2Runner) Input(attempted bool) control.PS2Input {
	return control.PS2Input{
		Attempted: attempted,
		Present:   r.ok,
		LX:        r.LX,
		LY:        r.LY,
		RX:        r.RX,
		RY:        r.RY,
		Buttons:   r.Buttons,
		Pressed:   r.Pressed,
	}
}
