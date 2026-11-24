package device

import (
	"machine"
	"sync/atomic"
)

const (
	STORM_WINDOW_US = 10000
	STORM_THRESHOLD = 5
	COOLDOWN_US     = 100000
)

// DigitalSensor 映射配置
type DigitalSensor struct {
	Pin       machine.Pin
	BitIndex  uint8
	ActiveLow uint8
	LastState bool
}

// SensorHub 硬件配置
type SensorHub struct {
	sensors []*DigitalSensor

	// payload --> measured values
	// meas12: High16=meas1, Low16=meas2
	meas12 uint32
	// meas34: High16=meas3, Low16=meas4
	meas34 uint32

	sensorMask uint32
	reserved   uint32
}

func NewSensorHub() *SensorHub {
	return &SensorHub{
		sensors: make([]*DigitalSensor, 0),
	}
}

func (h *SensorHub) SensorMask() uint32 {
	return atomic.LoadUint32(&h.sensorMask)
}

// 注册开关量
func (h *SensorHub) RegisterDigital(pin machine.Pin, bitIndex uint8, activeLow uint8) {
	//pin.Configure(machine.PinConfig{Mode: machine.PinOutput})
	//pin.High()
	pin.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	h.sensors = append(h.sensors, &DigitalSensor{
		Pin:       pin,
		BitIndex:  bitIndex,
		ActiveLow: activeLow,
	})
}

// EnableDigitalInterrupts 为所有注册的数字传感器开启中断模式
func (h *SensorHub) EnableDigitalInterrupts() {
	for _, s := range h.sensors {
		sensor := s
		sensor.LastState = sensor.Pin.Get()
		var initialActive bool
		if sensor.ActiveLow == 1 {
			initialActive = !sensor.LastState
		} else {
			initialActive = sensor.LastState
		}
		h.UpdateDigitalBit(sensor.BitIndex, initialActive)

		callback := func(p machine.Pin) {
			//sensor.lastTriggerTime = now
			// 逻辑: Low (false) = 触发 (1), High (true) = 未触发 (0)
			// 比如红外传感器: 有障碍输出 Low
			state := p.Get()
			if state == sensor.LastState {
				return
			}
			s.LastState = state

			var active bool
			if sensor.ActiveLow == 1 {
				active = !state
			} else {
				active = state
			}
			h.UpdateDigitalBit(sensor.BitIndex, active)
		}

		sensor.Pin.SetInterrupt(machine.PinToggle, callback)
		//callback(sensor.Pin)
	}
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

func (h *SensorHub) UpdateMeasures(meas1, meas2, meas3, meas4 int32) {
	store := func(addr *uint32, vHigh, vLow int32) {
		if vHigh < 0 && vLow < 0 {
			return
		}
		for {
			oldPacked := atomic.LoadUint32(addr)
			newPacked := oldPacked
			if vHigh >= 0 {
				if vHigh > 65535 {
					vHigh = 65535
				}
				newPacked = (newPacked & 0x0000FFFF) | (uint32(vHigh) << 16)
			}
			if vLow >= 0 {
				if vLow > 65535 {
					vLow = 65535
				}
				newPacked = (newPacked & 0xFFFF0000) | (uint32(vLow))
			}
			if oldPacked == newPacked {
				return
			}
			if atomic.CompareAndSwapUint32(addr, oldPacked, newPacked) {
				return
			}
		}
	}
	store(&h.meas12, int32(meas1), int32(meas2))
	store(&h.meas34, int32(meas3), int32(meas4))
}

// UpdateSystemState 更新预留字段 (例如电池电压)
func (h *SensorHub) UpdateSystemState(val uint32) {
}

func (h *SensorHub) ScanDigital() {
	var mask uint32 = 0
	for _, sensor := range h.sensors {
		state := sensor.Pin.Get()
		var active bool

		if sensor.ActiveLow == 1 {
			active = !state
		} else {
			active = state
		}
		if active {
			mask |= 1 << sensor.BitIndex
		}
	}
	atomic.StoreUint32(&h.sensorMask, mask)
}

// Snapshot 获取全量快照
func (h *SensorHub) Snapshot() (uint16, uint16, uint16, uint16, uint32, uint32) {
	raw12 := atomic.LoadUint32(&h.meas12)
	raw34 := atomic.LoadUint32(&h.meas34)

	// 2. 拆解数据
	// 高16位右移，低16位用掩码取
	d1 := uint16(raw12 >> 16)
	d2 := uint16(raw12 & 0xFFFF)
	d3 := uint16(raw34 >> 16)
	d4 := uint16(raw34 & 0xFFFF)

	// 3. 读取其他状态
	mask := atomic.LoadUint32(&h.sensorMask)
	res := atomic.LoadUint32(&h.reserved)

	return d1, d2, d3, d4, mask, res
}
