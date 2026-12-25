//go:build tinygo

// Package line 读取 5 路低有效反射式红外循迹传感器（压黑线=低电平，配置为上拉输入）。
package line

import "machine"

// Sensor 持有最多 5 路循迹 GPIO 引脚。
type Sensor struct {
	pins [5]machine.Pin
}

// NewSensor 将最多 5 个循迹引脚配置为上拉输入；未传入槽位设为 machine.NoPin。
func NewSensor(pins ...machine.Pin) *Sensor {
	s := &Sensor{}
	for i := range s.pins {
		s.pins[i] = machine.NoPin
	}
	for i := 0; i < len(pins) && i < len(s.pins); i++ {
		if pins[i] == machine.NoPin {
			continue
		}
		pins[i].Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		s.pins[i] = pins[i]
	}
	return s
}

// Read 返回 5 路原始 GPIO 电平（true = 高电平；未配置槽位返回 true）。
func (s *Sensor) Read() [5]bool {
	var raw [5]bool
	for i := range s.pins {
		if s.pins[i] == machine.NoPin {
			raw[i] = true
			continue
		}
		raw[i] = s.pins[i].Get()
	}
	return raw
}

// ReadActive 返回经低有效取反后的 5 路压线状态（true = 检测到黑线）。
func (s *Sensor) ReadActive() [5]bool {
	raw := s.Read()
	var active [5]bool
	for i := range raw {
		active[i] = !raw[i]
	}
	return active
}
