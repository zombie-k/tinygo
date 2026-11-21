package device

import (
	"machine"
	"sync/atomic"
)

// SensorHub 是板载传感器的**并发状态仓**（不是线路协议）。
// 线路编码请用 pkg/ioctrl（TelemetryFromSnapshot）。
//
// 数字量：RegisterDigital + 中断/Scan → DigitalMask。
// 模拟/派生量：SetDistance / SetYawCenti / SetEncoders / SetFlags。

// Snapshot 一次原子可读的全量快照（字段有明确语义）。
type Snapshot struct {
	DistMM      uint16 // 毫米；0 且 Flags 无 FlagDistValid → 无效
	YawCenti    int16  // 偏航 0.01°
	EncLeft     int16  // 左轮原始计数/速度（由上层约定）
	EncRight    int16
	DigitalMask uint32
	Flags       uint16
	Seq         uint16 // 每次 Snapshot 自增，便于上位机丢包检测
}

// Flags 位定义（与 ioctrl 遥测 Flags 一致）
const (
	FlagDistValid uint16 = 1 << 0
	FlagReady     uint16 = 1 << 1
	FlagModeShift        = 8
	FlagModeMask  uint16 = 0x3 << FlagModeShift // 2 bit 模式
)

func FlagWithMode(base uint16, mode uint8) uint16 {
	return (base &^ FlagModeMask) | (uint16(mode&0x3) << FlagModeShift)
}

// DigitalSensor 一路开关量映射到 mask 的 bit。
type DigitalSensor struct {
	Pin       machine.Pin
	BitIndex  uint8
	ActiveLow uint8
	LastState bool
}

// SensorHub 硬件+派生量配置。
type SensorHub struct {
	sensors []*DigitalSensor

	// measPack0: hi=DistMM, lo=uint16(YawCenti)
	measPack0 uint32
	// measPack1: hi=uint16(EncLeft), lo=uint16(EncRight)
	measPack1 uint32

	sensorMask uint32
	flags      uint32 // 低 16 位有效
	seq        uint32
}

func NewSensorHub() *SensorHub {
	return &SensorHub{sensors: make([]*DigitalSensor, 0)}
}

func (h *SensorHub) SensorMask() uint32 {
	return atomic.LoadUint32(&h.sensorMask)
}

// RegisterDigital 注册开关量（上拉输入）。bitIndex 建议用 ioctrl.Bit* 常量。
func (h *SensorHub) RegisterDigital(pin machine.Pin, bitIndex uint8, activeLow uint8) {
	pin.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	h.sensors = append(h.sensors, &DigitalSensor{
		Pin:       pin,
		BitIndex:  bitIndex,
		ActiveLow: activeLow,
	})
}

// EnableDigitalInterrupts 边沿中断更新 mask。
func (h *SensorHub) EnableDigitalInterrupts() {
	for _, s := range h.sensors {
		sensor := s
		sensor.LastState = sensor.Pin.Get()
		h.UpdateDigitalBit(sensor.BitIndex, activeLevel(sensor.ActiveLow, sensor.LastState))

		sensor.Pin.SetInterrupt(machine.PinToggle, func(p machine.Pin) {
			state := p.Get()
			if state == sensor.LastState {
				return
			}
			sensor.LastState = state
			h.UpdateDigitalBit(sensor.BitIndex, activeLevel(sensor.ActiveLow, state))
		})
	}
}

func activeLevel(activeLow uint8, state bool) bool {
	if activeLow == 1 {
		return !state
	}
	return state
}

func (h *SensorHub) UpdateDigitalBit(bitIndex uint8, active bool) {
	for {
		oldMask := atomic.LoadUint32(&h.sensorMask)
		newMask := oldMask
		if active {
			newMask |= 1 << bitIndex
		} else {
			newMask &^= 1 << bitIndex
		}
		if atomic.CompareAndSwapUint32(&h.sensorMask, oldMask, newMask) {
			return
		}
	}
}

// SetDistance mm；传 <0 表示本周期无效（清 FlagDistValid，Dist 置 0）。
func (h *SensorHub) SetDistance(mm int32) {
	for {
		old := atomic.LoadUint32(&h.measPack0)
		flags := atomic.LoadUint32(&h.flags)
		var dist uint16
		var newFlags uint32
		if mm < 0 {
			dist = 0
			newFlags = flags &^ uint32(FlagDistValid)
		} else {
			if mm > 65535 {
				mm = 65535
			}
			dist = uint16(mm)
			newFlags = flags | uint32(FlagDistValid)
		}
		newPack := (old & 0x0000FFFF) | (uint32(dist) << 16)
		if !atomic.CompareAndSwapUint32(&h.flags, flags, newFlags) {
			continue
		}
		if atomic.CompareAndSwapUint32(&h.measPack0, old, newPack) {
			return
		}
	}
}

// SetYawCenti 偏航，单位 0.01°（写入时截断到 int16）。
func (h *SensorHub) SetYawCenti(v int32) {
	if v > 32767 {
		v = 32767
	}
	if v < -32768 {
		v = -32768
	}
	u := uint16(int16(v))
	for {
		old := atomic.LoadUint32(&h.measPack0)
		newPack := (old & 0xFFFF0000) | uint32(u)
		if atomic.CompareAndSwapUint32(&h.measPack0, old, newPack) {
			return
		}
	}
}

// SetEncoders 左右编码器/速度原始值（int16 范围）。
func (h *SensorHub) SetEncoders(left, right int32) {
	cl := clampI16(left)
	cr := clampI16(right)
	packed := (uint32(uint16(cl)) << 16) | uint32(uint16(cr))
	atomic.StoreUint32(&h.measPack1, packed)
}

// SetFlags 覆盖 flags（保留调用方组装好的位，含模式）。
func (h *SensorHub) SetFlags(f uint16) {
	atomic.StoreUint32(&h.flags, uint32(f))
}

// OrFlags / ClearFlags 按位改。
func (h *SensorHub) OrFlags(f uint16) {
	for {
		old := atomic.LoadUint32(&h.flags)
		if atomic.CompareAndSwapUint32(&h.flags, old, old|uint32(f)) {
			return
		}
	}
}

func (h *SensorHub) ClearFlags(f uint16) {
	for {
		old := atomic.LoadUint32(&h.flags)
		if atomic.CompareAndSwapUint32(&h.flags, old, old&^uint32(f)) {
			return
		}
	}
}

// ScanDigital 轮询刷新全部数字位（不用中断时）。
func (h *SensorHub) ScanDigital() {
	var mask uint32
	for _, sensor := range h.sensors {
		if activeLevel(sensor.ActiveLow, sensor.Pin.Get()) {
			mask |= 1 << sensor.BitIndex
		}
	}
	atomic.StoreUint32(&h.sensorMask, mask)
}

// Snapshot 读取一致视图，并使 Seq++。
func (h *SensorHub) Snapshot() Snapshot {
	raw0 := atomic.LoadUint32(&h.measPack0)
	raw1 := atomic.LoadUint32(&h.measPack1)
	mask := atomic.LoadUint32(&h.sensorMask)
	flags := uint16(atomic.LoadUint32(&h.flags))
	seq := uint16(atomic.AddUint32(&h.seq, 1))

	return Snapshot{
		DistMM:      uint16(raw0 >> 16),
		YawCenti:    int16(uint16(raw0 & 0xFFFF)),
		EncLeft:     int16(uint16(raw1 >> 16)),
		EncRight:    int16(uint16(raw1 & 0xFFFF)),
		DigitalMask: mask,
		Flags:       flags,
		Seq:         seq,
	}
}

func clampI16(v int32) int16 {
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
}
