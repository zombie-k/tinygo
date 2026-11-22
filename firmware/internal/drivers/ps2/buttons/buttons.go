// Package buttons 解码 PlayStation 手柄回复中的低有效按键字，并跟踪按下边沿。
//
// 硬件语义：线上格式低有效，位为 0 表示按键被按住，所以零初始化的按键字
// 会被误读成"全部按下"。
// 边界：首个有效包之前，State 报告没有任何按键按下；首个包同时写入 current
// 和 last，作为边沿检测基线，因此连接时就按住的键不会产生假按下。
// Pressed 只在"位发生变化且当前为按下"时为真，释放不算按下边沿。
// 去抖与采样周期由调用方决定，本包不做滤波。
package buttons

// State 保存当前和上一次的原始低有效按键字。
type State struct {
	current uint16
	last    uint16
	valid   bool
}

// Apply 记录一个有效包中的原始低有效按键字。
func (s *State) Apply(raw uint16) {
	if !s.valid {
		// 首个有效包：同时写入 current 和 last，使其成为基线且不产生边沿。
		s.current = raw
		s.last = raw
		s.valid = true
		return
	}
	s.last = s.current
	s.current = raw
}

// Down 报告 mask 对应的按键当前是否被按住。首个有效包之前恒为 false。
// 取反 ^current 后再与 mask 相与，即把低有效位转成"1=按下"。
func (s *State) Down(mask uint16) bool {
	if !s.valid {
		return false
	}
	return ^s.current&mask != 0
}

// Pressed 报告自上一个有效包以来 mask 是否发生了按下边沿。
// 两个条件缺一不可：位发生了变化（last^current），且当前为按下状态
// （^current），因此释放和持续按住都不会报告边沿。首个包只建立基线。
func (s *State) Pressed(mask uint16) bool {
	if !s.valid {
		return false
	}
	return (s.last^s.current)&mask != 0 && ^s.current&mask != 0
}
