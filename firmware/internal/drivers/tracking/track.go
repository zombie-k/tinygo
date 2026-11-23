// Package tracking 读取五路反射式循迹传感器。
//
// 硬件接口：五个 GPIO 配置为上拉输入；传感器板通常开漏输出，压到黑线时
// 把引脚拉低。单位/语义：Read 返回的是引脚原始电平，true 表示高电平，不做
// 任何误差或权重计算——低有效取反由应用层完成。边界：最多接纳五个引脚，
// 多余的参数被忽略；未传入的槽位保持零值 Pin。
package tracking

import (
	"machine"

	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// Tracker 持有五路循迹引脚。
//
// Read 返回引脚原始电平：true 表示引脚为高。传感器通常低有效，所以应用层
// 需要先取反（true = 检测到线）再交给控制层。
type Tracker struct {
	pins [5]machine.Pin
}

// NewTracker 把最多五个传感器引脚配置为上拉输入。引脚少于五个时，剩余
// 槽位保持 machine.Pin 零值，Read 仍会返回对应（无效）引脚的电平。
func NewTracker(pins ...machine.Pin) *Tracker {
	t := &Tracker{}
	for i := 0; i < len(pins) && i < len(t.pins); i++ {
		pins[i].Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		t.pins[i] = pins[i]
	}
	return t
}

// Read 逐路读取五个引脚，返回原始电平数组（true = 高电平）。
// 这里只采样，不计算循迹误差；低有效取反与偏差计算属于应用层职责。
func (t *Tracker) Read() [5]bool {
	var raw [5]bool
	for i := range t.pins {
		raw[i] = t.pins[i].Get()
	}
	return raw
}

// GetPinState 把原始电平格式化成显示字符串，例如 " 1 0 1 0 1"。
// 每路前导一个空格，便于直接贴上 OLED 的定宽行；不做低有效取反。
func (t *Tracker) GetPinState() string {
	state := ""
	for i := range t.pins {
		v := 0
		if t.pins[i].Get() {
			v = 1
		}
		state += " " + textfmt.Itoa(v)
	}
	return state
}
