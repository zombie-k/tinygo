package ps2

// ButtonState 解码 PlayStation 回复中的低有效按键字，并跟踪按下/释放边沿。
//
// 硬件语义：线上格式低有效，位为 0 表示按键被按住，所以零初始化的按键字
// 会被误读成“全部按下”。
// 边界：首个有效包之前，报告没有任何按键按下；首个包同时写入 current
// 和 last 作为边沿基线，连接时就按住的键不会产生假按下/假释放。
// 去抖与采样周期由调用方决定，本类型不做滤波。
//
// PlayStation 内嵌本类型，因而对外直接暴露 Down / Pressed / Released；
// apply 由 ReadGamepad 在收到按键字节后调用。
type ButtonState struct {
	current uint16
	last    uint16
	valid   bool
}

// apply 记录一个包中的原始低有效按键字。
func (s *ButtonState) apply(raw uint16) {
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

// Reset 清除基线有效标志，供掉线重连后重建按键边沿基线。
func (s *ButtonState) Reset() {
	s.current = 0
	s.last = 0
	s.valid = false
}

// Down 报告 mask 对应的按键当前是否被按住。首个有效包之前恒为 false。
// 取反 ^current 后再与 mask 相与，即把低有效位转成“1=按下”。
func (s *ButtonState) Down(mask uint16) bool {
	if !s.valid {
		return false
	}
	return ^s.current&mask != 0
}

// Pressed 报告自上一个有效包以来 mask 中是否有任一按键发生了按下边沿（高→低）。
// 按位计算 (last &^ current) & mask，确保多键掩码下释放某键不会误报另一持续按住的键。
func (s *ButtonState) Pressed(mask uint16) bool {
	if !s.valid {
		return false
	}
	return ((s.last &^ s.current) & mask) != 0
}

// Released 报告自上一个有效包以来 mask 中是否有任一按键发生了释放边沿（低→高）。
// 按位计算 (^last & current) & mask，确保多键掩码下持续按住某键不会屏蔽另一键的释放边沿。
func (s *ButtonState) Released(mask uint16) bool {
	if !s.valid {
		return false
	}
	return ((^s.last & s.current) & mask) != 0
}
