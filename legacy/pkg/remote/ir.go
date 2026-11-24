package remote

import (
	"github.com/zombie-k/tinygo/pkg/dwt"
	"machine"
)

// NEC 协议参数 (微秒)
const (
	NEC_HEADER = 13500
	NEC_REPEAT = 11250
	NEC_BIT1   = 2250
	NEC_BIT0   = 1120
	TOLERANCE  = 350 // 稍微放宽容差到 350us
)

type FuncHandler func(code uint32)

type Receiver struct {
	pin      machine.Pin
	lastTime uint32
	buffer   uint32
	bitCount int
	handler  FuncHandler
}

func NewReceiver(pin machine.Pin, handler FuncHandler) *Receiver {
	pin.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	r := &Receiver{
		pin:     pin,
		handler: handler,
	}
	r.pin.SetInterrupt(machine.PinFalling, r.handleInterrupt)
	return r
}

func (r *Receiver) handleInterrupt(pin machine.Pin) {
	if !dwt.Enable() {
		return
	}

	now := dwt.Get()
	diff := now - r.lastTime
	r.lastTime = now

	diffUs := dwt.CyclesToMicros(diff)

	// --- 状态机解析 ---

	// 1. 引导码 (Start Bit)
	if r.match(diffUs, NEC_HEADER) {
		r.buffer = 0
		r.bitCount = 0
		return
	}

	// 2. 重复码 (Repeat) - 按住不放时发送
	if r.match(diffUs, NEC_REPEAT) {
		return
	}

	// 3. 数据位解析
	if r.bitCount < 32 {
		if r.match(diffUs, NEC_BIT1) {
			// 逻辑 1 (LSB First: 低位在前)
			r.buffer |= 1 << r.bitCount
			r.bitCount++
		} else if r.match(diffUs, NEC_BIT0) {
			r.bitCount++
		} else {
			// 噪声或错误时序，重置状态机
			r.bitCount = 0
			r.buffer = 0
		}
		// 4. 接收完整 (32位)
		if r.bitCount == 32 {
			if r.handler != nil {
				r.handler(r.buffer)
			}
			// 重置，准备下一帧
			r.bitCount = 0
		}
	}
}

func (r *Receiver) match(val, target uint32) bool {
	if val > target {
		return val-target < TOLERANCE
	}
	return target-val < TOLERANCE
}
