// Package tracking 读取 5 路红外反射式循迹传感器，输出黑线相对车身中心的偏差。
//
// 传感器电平约定：每路探头为“低电平有效”。探头位于黑线上方时，红外光被吸收、
// 反射弱，模块输出低电平（GND）；位于白色地面时反射强，经上拉输出高电平。
// 因此代码把引脚配置为 PinInputPullup，读到 false 即表示该路压线。
//
// 权重与符号约定：5 路探头按从左到右编号 0..4，权重依次为
// +200、+100、0、-100、-200。正误差表示黑线偏左（需要左转修正），负误差表示
// 黑线偏右，误差可直接作为转向量的符号使用。
//
// 多路同时压线时，对所有触发路取权重的算术平均（加权质心），得到比单路 100
// 更细的分辨率；全部未压线时返回 0，表示丢线，lastError 保留上一次有效值，
// 上层可据此保持转向或原地搜索。
package tracking

import (
	"github.com/zombie-k/tinygo/pkg/tool"
	"machine"
)

/*
================================================================================
5 路循迹权重表（从左到右）
================================================================================
  下标 i      0      1      2      3      4
  位置       最左   左中   正中   右中   最右
  权重      +200   +100     0    -100   -200
  压线电平   Low    Low    Low    Low    Low（上拉输入，低有效）
--------------------------------------------------------------------------------
  单路：error = 该路权重
  多路：error = Σ(触发路权重) / 触发路数        （加权质心）
  全白：error = 0（丢线），lastError 保留上次有效值
  符号：正=线偏左（需左转），负=线偏右（需右转）
  例：最左+左中同时压线 → (200+100)/2 = +150
================================================================================
*/

// Tracker 保存 5 路循迹引脚及上一次有效误差。
type Tracker struct {
	pins      [5]machine.Pin
	lastError int32 // 最近一次有效（非丢线）的误差，供上层丢线策略参考
}

// NewTracker 创建循迹传感器对象。pins 按从左到右的顺序传入（最多 5 路），
// 每路配置为内部上拉输入；未传入的位置保持零值 Pin，不会被读取。
func NewTracker(pins ...machine.Pin) *Tracker {
	t := &Tracker{}
	for i := range pins {
		pins[i].Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		t.pins[i] = pins[i]
	}
	return t
}

// GetErrors 计算黑线相对车身中心的横向偏差。
//
// 对每一路低电平（压线）的通道，累加其权重 weight[i] = 200 - i*100：
//
//	error = Σ weight[i] / activeCount   （只统计压线通道）
//
// 取平均相当于求所有触发探头的加权质心。例如：
//   - 仅最左路压线：200/1 = +200（黑线在最左，需大幅左转）
//   - 1、2 两路同时压线：(100+0)/2 = +50（黑线略偏左，细分辨率）
//   - 仅最右路压线：-200/1 = -200
//
// 全部通道为高电平（activeCount==0）时返回 0：这通常表示丢线。lastError 会保留
// 上一次有效误差，上层可用它决定继续按原方向转向或原地搜索；上方注释掉的 ±300
// 是“按上次方向外推”的旧策略，当前未启用。
func (t *Tracker) GetErrors() int32 {
	sum := int32(0)
	activeCount := int32(0)
	//print("tracker [")
	for i := range t.pins {
		s := t.pins[i].Get()
		if !s {
			sum = sum + int32(200-i*100)
			activeCount++
		}
		//print(" " + strconv.FormatBool(s))
	}
	//println(" ]")

	if activeCount == 0 {
		//	if t.lastError < 0 {
		//		return 300
		//	}
		//	if t.lastError > 0 {
		//		return -300
		//	}
		return 0
	}

	errorVal := sum / activeCount
	t.lastError = errorVal
	return errorVal
}

// GetMask 返回 5 路循迹的位掩码，bit0..bit4 对应引脚 0..4。
// 低电平表示压线/触发，置 1。
//
// 位序与 NewTracker 传入的引脚顺序一致（bit0 为最左路，bit4 为最右路）：
// 仅中间压线 -> 0b00100 = 4；最左与最右同时压线 -> 0b10001 = 17。
// 位掩码便于上层做模式匹配，例如识别十字路口（多路同时触发）或全丢线（0）。
func (t *Tracker) GetMask() uint16 {
	var mask uint16
	for i := range t.pins {
		if !t.pins[i].Get() {
			mask |= 1 << uint(i)
		}
	}
	return mask
}

// GetPinState 返回 5 路电平的字符串形式，供串口/OLED 调试打印。
// 1 表示高电平（未压线），0 表示低电平（压线），顺序为引脚 0..4，
// 例如 " 1 1 0 1 1" 表示只有中间一路检测到黑线。
func (t *Tracker) GetPinState() string {
	state := ""
	for i := range t.pins {
		s := t.pins[i].Get()
		if s {
			state += " " + tool.Itoa(1)
		} else {
			state += " " + tool.Itoa(0)
		}
	}
	return state
}
