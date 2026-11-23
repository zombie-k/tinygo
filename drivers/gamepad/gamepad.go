// Package gamepad 定义游戏手柄接口，并提供 PS2 手柄的位操作实现。
//
// 按键为低电平有效：状态位=0 表示按下；Button()/ButtonPressed() 内部取反。
// 摇杆原始值 0..255，中心约 128；Stick() 返回 -90..90（含死区，与旧固件一致）。
package gamepad

// Buttons 是 16 位按键掩码。
type Buttons uint16

// PS2 按键位定义（与读回字节 3/4 拼成的位图一致）。
const (
	BtnSelect   Buttons = 0x0001
	BtnL3       Buttons = 0x0002
	BtnR3       Buttons = 0x0004
	BtnStart    Buttons = 0x0008
	BtnPadUp    Buttons = 0x0010
	BtnPadRight Buttons = 0x0020
	BtnPadDown  Buttons = 0x0040
	BtnPadLeft  Buttons = 0x0080
	BtnL2       Buttons = 0x0100
	BtnR2       Buttons = 0x0200
	BtnL1       Buttons = 0x0400
	BtnR1       Buttons = 0x0800
	BtnTriangle Buttons = 0x1000
	BtnCircle   Buttons = 0x2000
	BtnCross    Buttons = 0x4000
	BtnSquare   Buttons = 0x8000
)

// Axis 是摇杆通道，索引对应读包字节 5..8。
type Axis uint8

const (
	AxisRX Axis = 0 // 右摇杆 X
	AxisRY Axis = 1 // 右摇杆 Y
	AxisLX Axis = 2 // 左摇杆 X
	AxisLY Axis = 3 // 左摇杆 Y
)

// State 是一次读包解析结果。
type State struct {
	ID      byte
	Buttons Buttons
	Sticks  [4]int16 // RX/RY/LX/LY，已归一化 -90..90
	Raw     [4]byte  // 原始 0..255
	Valid   bool
}

// Gamepad 是手柄接口。
type Gamepad interface {
	Read() bool                         // 读取一次；成功返回 true
	Config(pressures, rumble bool) bool // 握手/切模拟模式
	Connected() bool
	Button(Buttons) bool
	ButtonPressed(Buttons) bool
	Stick(Axis) int16
	Type() string
}
