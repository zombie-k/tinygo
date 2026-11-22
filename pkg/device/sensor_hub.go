// Package device 汇总板载开关量传感器与测距传感器，维护一个可被多个
// goroutine/中断安全读取的传感器快照（SensorHub）。
//
// # 开关量（数字传感器）
//
// 红外避障、循迹等数字传感器通常为低电平有效（ActiveLow=1）：检测到
// 目标时输出低电平。注册时把引脚配置为上拉输入，并在电平变化时通过
// PinToggle 中断回调，把状态写入位图 sensorMask 的第 BitIndex 位。
// 上拉保证传感器开漏输出或断线时读到确定的“未触发”电平。
//
// # 无锁并发
//
// sensorMask 与打包后的测距值只用 sync/atomic 的 CAS 循环更新：
// 中断/协程写、任意读者读，均不需要互斥锁，也不会在 MCU 上引入
// 优先级反转或关中断窗口。
//
// # 测距值打包
//
// 四个测距值两两打包进两个 uint32：meas12 高 16 位为 meas1、低 16 位
// 为 meas2；meas34 高 16 位为 meas3、低 16 位为 meas4。这样 Snapshot
// 只需两次原子读即可得到 4 个值，并保证同一 uint32 内的两个值来自
// 同一次更新，减少撕裂窗口。负值表示“本次无有效测量”，会被跳过而
// 不写入；超过 65535 的值饱和到 65535。
// Storm/Cooldown 常量是为上层消抖/事件风暴抑制预留的窗口参数，
// 当前 SensorHub 内部不直接使用。
package device

import (
	"machine"
	"sync/atomic"
)

/*
================================================================================
SensorHub 位图与打包格式（先看这里）
================================================================================
sensorMask（uint32）：
  bit0 左红外   bit1 右红外   bit2 左后红外  bit3 右后红外
  bit4 碰撞     bit8..12 五路循迹（BitLineBase=8）
  bit16.. 自定义
  值为 1 表示“触发/压线”（已按 ActiveLow 归一化）。
--------------------------------------------------------------------------------
测距值打包（两个 uint32）：
  meas12 = [ meas1(高16位) | meas2(低16位) ]
  meas34 = [ meas3(高16位) | meas4(低16位) ]
  Snapshot → (d1,d2,d3,d4,mask,reserved)
  负值=本次无有效值，跳过不写；>65535 饱和到 65535。
--------------------------------------------------------------------------------
并发：中断/协程用 atomic.CompareAndSwap 更新位图与打包值，读者用
atomic.Load 读取，无锁、无临界区。
================================================================================
*/

// 事件风暴抑制的预留参数：在 StormWindowUs 微秒窗口内触发超过
// StormThreshold 次视为风暴，随后 CooldownUs 微秒内忽略重复事件。
const (
	StormWindowUs  = 10000
	StormThreshold = 5
	CooldownUs     = 100000
)

// DigitalSensor 映射配置：一个数字传感器绑定到引脚和位图中的一位。
type DigitalSensor struct {
	Pin       machine.Pin // 传感器输入引脚
	BitIndex  uint8       // 在 sensorMask 中的位号（0..31）
	ActiveLow uint8       // 1 表示低电平有效（触发时引脚为 Low）
	LastState bool        // 上次读取的原始电平，用于中断去重
}

// SensorHub 硬件配置
type SensorHub struct {
	sensors []*DigitalSensor

	// payload --> measured values
	// meas12: High16=meas1, Low16=meas2
	meas12 uint32
	// meas34: High16=meas3, Low16=meas4
	meas34 uint32

	sensorMask uint32 // 数字传感器位图，每个 bit 对应一个传感器
	reserved   uint32 // 预留（如电池电压等系统状态）
}

// NewSensorHub 创建空的传感器集合，之后通过 RegisterDigital 注册。
func NewSensorHub() *SensorHub {
	return &SensorHub{
		sensors: make([]*DigitalSensor, 0),
	}
}

// SensorMask 原子读取当前数字传感器位图。
func (h *SensorHub) SensorMask() uint32 {
	return atomic.LoadUint32(&h.sensorMask)
}

// 注册开关量
// 引脚配置为上拉输入（默认高电平=未触发），记录位号与有效极性；
// 此时只登记，不开启中断，需再调用 EnableDigitalInterrupts。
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

// EnableDigitalInterrupts 为所有注册的数字传感器开启中断模式。
//
// 对每个传感器：先采样当前电平并写入初始位图状态，再注册 PinToggle
// （上升沿+下降沿）中断。回调里读取原始电平，若与 LastState 相同则
// 忽略（部分引脚会在配置时产生伪中断）；只有真正跳变时才按 ActiveLow
// 换算成“是否触发”，并原子更新位图。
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
		// 上电时同步一次位图，保证中断开启前的状态不丢失。
		h.UpdateDigitalBit(sensor.BitIndex, initialActive)

		callback := func(p machine.Pin) {
			//sensor.lastTriggerTime = now
			// 逻辑: Low (false) = 触发 (1), High (true) = 未触发 (0)
			// 比如红外传感器: 有障碍输出 Low
			state := p.Get()
			if state == sensor.LastState {
				return // 电平未变化：抖动或伪中断，忽略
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

// UpdateDigitalBit 原子地把位图中 bitIndex 位置为 active（1）或清零（0）。
//
// 使用 CAS 循环而非“读-改-写”：多个传感器中断可能并发更新同一个
// sensorMask，CAS 失败说明期间有其他位被修改，重试即可（基于最新值
// 重新计算），不会丢失其他传感器的更新，也无需关中断。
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

// UpdateMeasures 更新四路测距值，每两路打包进一个 uint32：
// meas12 高 16 位 = meas1、低 16 位 = meas2；meas34 同理。
//
// 约定负值表示该路本次无有效测量：跳过对应半字，保留旧值（若两路
// 都为负则完全不写）。非负值超过 65535 时饱和到 65535，避免截断。
// 更新通过 CAS 完成，保证读端不会看到“高半字已更新、低半字还是旧值”
// 之外的中间态，同一 uint32 内的两次写仍可能各来自不同批次，但每个
// 半字都是某个完整测量值。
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
// 当前为空实现，仅保留接口；reserved 始终为 0。
func (h *SensorHub) UpdateSystemState(val uint32) {
}

// ScanDigital 轮询读取所有数字传感器的当前电平，重新计算整个位图，
// 并一次性原子写回。适用于未开启中断（或中断不可靠）的场景；
// 与 EnableDigitalInterrupts 的中断式更新二选一使用。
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

// Snapshot 获取全量快照：依次返回 meas1..meas4（各 16 位）、
// 数字传感器位图和预留字段。
//
// 两次原子读 meas12/meas34 再加两次状态读，整体不是同一个瞬间的
// 严格快照，但每个字段本身不会被撕裂，足以满足遥测上报的需要。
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
