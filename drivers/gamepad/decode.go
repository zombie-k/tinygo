package gamepad

/*
================================================================================
PS2 读包解码（纯逻辑）
================================================================================
9 字节读包（0x42）：
  0: 0x01
  1: ID（0x41 数字 / 0x73 模拟 / 0x79 压力；高半字节必须为 0x7）
  2: 0x5A
  3: 按键低 8 位
  4: 按键高 8 位
  5: RX   6: RY   7: LX   8: LY
--------------------------------------------------------------------------------
buttons = uint16(byte4)<<8 | uint16(byte3)；bit=0 表示按下。
摇杆：StickPercent(raw) 把 0..255 线性映射到 -90..90；
      中心死区 118..138 返回 0（抑制抖动）。
================================================================================
*/

const (
	stickCenter = 128
	stickDeadLo = 118
	stickDeadHi = 138
)

// Decode 解析 9 字节 PS2 读包。
func Decode(packet []byte) (State, bool) {
	if len(packet) < 9 {
		return State{}, false
	}
	if packet[1]&0xF0 != 0x70 {
		return State{}, false
	}
	raw := [4]byte{packet[5], packet[6], packet[7], packet[8]}
	state := State{
		ID:      packet[1],
		Buttons: Buttons(uint16(packet[4])<<8 | uint16(packet[3])),
		Raw:     raw,
		Valid:   true,
	}
	for i, v := range raw {
		state.Sticks[i] = StickPercent(v)
	}
	return state, true
}

// StickPercent 把 0..255 的摇杆原始值映射为 -90..90，中心死区为 0。
func StickPercent(raw byte) int16 {
	if raw >= stickDeadLo && raw <= stickDeadHi {
		return 0
	}
	return int16((int(raw) - stickCenter) * 90 / stickCenter)
}

// Down 判断按键当前是否按下（低有效）。
func Down(buttons, b Buttons) bool {
	return (^buttons & b) != 0
}

// Pressed 判断按键是否在本次采样刚按下（上升沿）。
func Pressed(prev, cur, b Buttons) bool {
	return ((prev^cur)&b) != 0 && Down(cur, b)
}
