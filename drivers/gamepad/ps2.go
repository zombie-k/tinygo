//go:build tinygo

package gamepad

import (
	"github.com/zombie-k/tinygo/pkg/dwt"
	"machine"
)

/*
================================================================================
PS2 位操作时序（软件 SPI 风格）
================================================================================
ATTN  ‾‾|________________________________|‾‾
CLK   ‾‾|_|‾|_|‾|_|‾|_| (每 bit 一个低-高)
CMD    -- 主机在 CLK 低电平前设置 bit，LSB 先发
DAT    -- 从机在 CLK 低电平后返回 bit，LSB 先收
--------------------------------------------------------------------------------
一次传输 9 字节：0x01, 命令(0x42/0x43/...), 0x00, 参数...
0x42 读回：ID、按键、摇杆；ID 高半字节 0x7 表示有效。
================================================================================
*/

const (
	cmdRead      = 0x42
	cmdConfig    = 0x43
	cmdSetMode   = 0x44
	cmdQueryType = 0x45
	cmdRumble    = 0x4D
	cmdPressures = 0x4F

	ctrlClk       = 20 // µs
	ctrlClkHigh   = 20
	ctrlByteDelay = 16
)

var (
	enterConfig  = []byte{0x01, cmdConfig, 0x00, 0x01, 0x00}
	setMode      = []byte{0x01, cmdSetMode, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00}
	setPressures = []byte{0x01, cmdPressures, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00}
	exitConfig   = []byte{0x01, cmdConfig, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
	enableRumble = []byte{0x01, cmdRumble, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}
	typeRead     = []byte{0x01, cmdQueryType, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
)

// PS2 是 PlayStation 2 手柄接收器的软件 SPI 实现。
type PS2 struct {
	dat, cmd, att, clk machine.Pin

	data           [21]byte
	state          State
	lastButtons    Buttons
	readDelayMs    uint32
	controllerType byte
	lastReadCycle  uint32
	enRumble       bool
	enPressures    bool
	lastReadOK     bool
}

// NewPS2 配置引脚并等待接收器稳定。
func NewPS2(clk, att, cmd, dat machine.Pin) *PS2 {
	dat.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	cmd.Configure(machine.PinConfig{Mode: machine.PinOutput})
	att.Configure(machine.PinConfig{Mode: machine.PinOutput})
	clk.Configure(machine.PinConfig{Mode: machine.PinOutput})

	p := &PS2{
		dat:           dat,
		cmd:           cmd,
		att:           att,
		clk:           clk,
		readDelayMs:   1,
		lastReadCycle: dwt.Get(),
	}
	p.cmd.High()
	p.clk.High()
	p.att.High()
	dwt.Enable()
	dwt.DelayUs(10000)
	return p
}

func (p *PS2) shift(command byte) byte {
	var result byte
	for i := uint8(0); i < 8; i++ {
		if command&(1<<i) != 0 {
			p.cmd.High()
		} else {
			p.cmd.Low()
		}
		p.clk.Low()
		dwt.DelayUs(ctrlClk)
		if p.dat.Get() {
			result |= 1 << i
		}
		p.clk.High()
		dwt.DelayUs(ctrlClkHigh)
	}
	p.cmd.High()
	dwt.DelayUs(ctrlByteDelay)
	return result
}

func (p *PS2) sendCommand(cmd []byte) {
	p.att.Low()
	dwt.DelayUs(ctrlByteDelay)
	for _, b := range cmd {
		p.shift(b)
	}
	p.att.High()
	dwt.DelayUs(p.readDelayMs * 1000)
}

func (p *PS2) reconfig() {
	p.sendCommand(enterConfig)
	p.sendCommand(setMode)
	if p.enRumble {
		p.sendCommand(enableRumble)
	}
	if p.enPressures {
		p.sendCommand(setPressures)
	}
	p.sendCommand(exitConfig)
}

// Config 执行握手并切换到模拟/压力模式；成功返回 true。
func (p *PS2) Config(pressures, rumble bool) bool {
	p.Read()
	p.Read()
	if id := p.data[1]; id != 0x41 && id != 0x42 && id != 0x73 && id != 0x79 {
		return false
	}

	p.readDelayMs = 1
	for attempt := 0; attempt <= 10; attempt++ {
		p.sendCommand(enterConfig)
		dwt.DelayUs(ctrlByteDelay)
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(ctrlByteDelay)
		var temp [9]byte
		for i := 0; i < 9; i++ {
			temp[i] = p.shift(typeRead[i])
		}
		p.att.High()
		p.controllerType = temp[3]

		p.sendCommand(setMode)
		if rumble {
			p.sendCommand(enableRumble)
			p.enRumble = true
		}
		if pressures {
			p.sendCommand(setPressures)
			p.enPressures = true
		}
		p.sendCommand(exitConfig)

		if p.Read() {
			return true
		}
		p.readDelayMs++
	}
	return false
}

// Read 读取一次手柄状态；成功返回 true。
func (p *PS2) Read() bool {
	now := dwt.Get()
	elapsedUs := dwt.CyclesToMicros(now - p.lastReadCycle)
	if elapsedUs > 1_500_000 { // 1.5s 未读：手柄可能休眠/断连
		p.reconfig()
	}
	if elapsedUs < p.readDelayMs*1000 {
		dwt.DelayUs(p.readDelayMs*1000 - elapsedUs)
	}

	dword := [9]byte{0x01, cmdRead, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
	ok := false
	for retry := 0; retry < 5; retry++ {
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(ctrlByteDelay)

		for i := 0; i < 9; i++ {
			p.data[i] = p.shift(dword[i])
		}
		if p.data[1] == 0x79 {
			for i := 0; i < 12; i++ {
				p.data[i+9] = p.shift(0)
			}
		}
		p.att.High()

		if p.data[1]&0xF0 == 0x70 {
			ok = true
			break
		}
		p.reconfig()
		dwt.DelayUs(p.readDelayMs * 1000)
	}

	if !ok {
		if p.readDelayMs < 10 {
			p.readDelayMs++
		}
		p.lastReadOK = false
		p.lastReadCycle = dwt.Get()
		return false
	}

	p.lastButtons = p.state.Buttons
	state, valid := Decode(p.data[:9])
	p.state = state
	p.lastReadOK = valid
	p.lastReadCycle = dwt.Get()
	return valid
}

// Connected 返回最近一次读取是否成功。
func (p *PS2) Connected() bool { return p.lastReadOK }

// Button 判断按键当前是否按下。
func (p *PS2) Button(b Buttons) bool { return Down(p.state.Buttons, b) }

// ButtonPressed 判断按键是否刚按下。
func (p *PS2) ButtonPressed(b Buttons) bool {
	return Pressed(p.lastButtons, p.state.Buttons, b)
}

// Stick 返回摇杆归一化值 -90..90（与旧固件一致）。
func (p *PS2) Stick(axis Axis) int16 {
	if int(axis) >= len(p.state.Sticks) {
		return 0
	}
	return p.state.Sticks[axis]
}

// Type 返回控制器类型名称。
func (p *PS2) Type() string {
	switch p.controllerType {
	case 0x03:
		return "DualShock2"
	case 0x01:
		return "GuitarHero"
	case 0x0C:
		return "DualShock"
	default:
		return "Unknown"
	}
}
