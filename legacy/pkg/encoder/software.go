package encoder

import (
	"machine"
	"sync/atomic"
)

// ==========================================
//
//	双相正交编码器（AB相霍尔）(Quadrature SoftwareEncoder)
//
// ==========================================
type SoftwareEncoder struct {
	pinA  machine.Pin // A相
	pinB  machine.Pin // B相
	count int32       // 支持反转计数
	total int32
}

// NewSoftwareEncoder 创建正交编码器
// pinA: C1/A相, pinB: C2/B相
func NewSoftwareEncoder(pinA machine.Pin, pinB machine.Pin) *SoftwareEncoder {
	pinA.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pinB.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	e := &SoftwareEncoder{pinA: pinA, pinB: pinB}
	e.pinA.SetInterrupt(machine.PinToggle, e.handleInterrupt)
	e.pinB.SetInterrupt(machine.PinToggle, e.handleInterrupt)

	return e
}

// 通用中断处理函数
// 原理：通过异或逻辑判断方向
func (e *SoftwareEncoder) handleInterrupt(pin machine.Pin) {
	a := e.pinA.Get()
	b := e.pinB.Get()

	// 正交解码逻辑表：
	// 如果是 A 引脚触发：
	//    A上升沿(1) & B低(0) -> 正转++
	//    A上升沿(1) & B高(1) -> 反转--
	//    ...
	// 简化逻辑：如果是 A 变了，看 A 和 B 是否相同
	// 如果 A==B，说明是反转；如果 A!=B，说明是正转 (这取决于接线顺序)
	var delta int32
	if pin == e.pinA {
		if a == b {
			delta = -1
		} else {
			delta = 1
		}
	} else {
		if a != b {
			delta = -1
		} else {
			delta = 1
		}
	}
	atomic.AddInt32(&e.count, delta)
}

func (e *SoftwareEncoder) Get() int32 {
	return atomic.SwapInt32(&e.count, 0)
}

func (e *SoftwareEncoder) GetTotal() int32 {
	return atomic.LoadInt32(&e.total)
}
