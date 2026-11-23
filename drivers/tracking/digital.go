//go:build tinygo

package tracking

import "machine"

// Digital 是 5 路数字循迹传感器（低电平有效、内部上拉）的硬件实现。
type Digital struct {
	pins [5]machine.Pin
}

// NewDigital 配置并返回 5 路循迹传感器。pins 按从左到右传入。
func NewDigital(pins ...machine.Pin) *Digital {
	d := &Digital{}
	for i := range pins {
		pins[i].Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		d.pins[i] = pins[i]
	}
	return d
}

// Read 读取 5 路引脚；低电平=压线（Pins[i]=true）。
func (d *Digital) Read() Reading {
	var active [5]bool
	for i := range d.pins {
		active[i] = !d.pins[i].Get()
	}
	return Compute(active)
}
