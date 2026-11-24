package encoder

import (
	"machine"
	"sync/atomic"
)

// ==========================================
// 1. 光电编码器 (OPTICAL OpticalEncoder) - 单通道
// ==========================================
type OpticalEncoder struct {
	pin   machine.Pin
	count int32
	total int32
}

// NewOpticalEncoder 创建单通道光电编码器
// pin: 接入光耦 DO/OUT 的引脚
func NewOpticalEncoder(pin machine.Pin) *OpticalEncoder {
	pin.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	e := &OpticalEncoder{pin: pin, count: 0}

	e.pin.SetInterrupt(machine.PinToggle, e.handleInterrupt)
	return e
}

func (e *OpticalEncoder) handleInterrupt(pin machine.Pin) {
	atomic.AddInt32(&e.count, 1)
	atomic.AddInt32(&e.total, 1)
}

// GetAndReset 获取周期内的脉冲数 (绝对值)
func (e *OpticalEncoder) Get() int32 {
	return atomic.SwapInt32(&e.count, 0)
}

func (e *OpticalEncoder) GetTotal() int32 {
	return atomic.LoadInt32(&e.total)
}
