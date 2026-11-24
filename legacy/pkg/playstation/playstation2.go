package remote

import (
	"github.com/zombie-k/tinygo/pkg/dwt"
	"machine"
)

// ==========================================
// PS2 驱动逻辑 (Golang 风格重构)
// ==========================================

// 手柄通讯指令常量
const (
	COMMAND_READ          = 0x42 // 读取数据 (Data Read)
	COMMAND_CONFIG        = 0x43 // 配置模式 (Enter/Exit Config Mode)
	COMMAND_SET_MODE      = 0x44 // 模式切换 (Set Mode: Analog/Digital)
	COMMAND_QUERY_TYPE    = 0x45 // 查询手柄 ID/类型 (Query Controller Type)
	COMMAND_SETUP_RUMBLE  = 0x4D // 配置震动电机映射 (Setup Rumble/Motors)
	COMMAND_SET_PRESSURES = 0x4F // 开启/配置压力感应 (Set Pressures Configuration)
)

// 手柄模式与状态常量
const (
	MODE_DIGITAL  = 0x41 // 数字模式 (ID: 0x41, 数据长度 3 字节)
	MODE_ANALOG   = 0x73 // 类比模式 (ID: 0x73, 数据长度 9 字节)
	MODE_PRESSURE = 0x79 // 压力感应模式 (ID: 0x79, 数据长度 21 字节)
	ID_MASK       = 0xF0 // 用于提取 ID 高 4 位的掩码
	ID_CONFIGURED = 0x70 // 手柄处于已配置状态时的 ID 前缀
	HANDSHAKE_ACK = 0x5A // 成功握手后的响应字节
)

// 【PSB 系列】: PlayStation Buttons (数字按键)
// 只有 0 (按下) 和 1 (松开) 两种状态。
const (
	PSB_SELECT    = 0x0001
	PSBL3         = 0x0002
	PSBR3         = 0x0004
	PSB_START     = 0x0008
	PSB_PAD_UP    = 0x0010
	PSB_PAD_RIGHT = 0x0020
	PSB_PAD_DOWN  = 0x0040
	PSB_PAD_LEFT  = 0x0080
	PSBL2         = 0x0100
	PSBR2         = 0x0200
	PSBL1         = 0x0400
	PSBR1         = 0x0800
	PSB_TRIANGLE  = 0x1000 // 绿色 三角形
	PSB_CIRCLE    = 0x2000 // 红色 圆形
	PSB_CROSS     = 0x4000 // 蓝色 叉号 (X)
	PSB_SQUARE    = 0x8000 // 粉色 正方形
)

// 【PSS 系列】: PlayStation Sticks (摇杆通道)
// 对应 ps2Data 数组中的索引，读取 0-255 的模拟值。
const (
	PSSRX = 5 // 右摇杆 X 轴 (左右)
	PSSRY = 6 // 右摇杆 Y 轴 (上下)
	PSSLX = 7 // 左摇杆 X 轴 (左右)
	PSSLY = 8 // 左摇杆 Y 轴 (上下)
)

// 【PS 系列】: PlayStation Pressure (按键压力感应)
// 仅在 MODE_PRESSURE 模式下有效，返回按键被按下的力度 (0-255)。
const (
	PS_PAD_RIGHT = 9
	PS_PAD_LEFT  = 10
	PS_PAD_UP    = 11
	PS_PAD_DOWN  = 12
	PS_TRIANGLE  = 13
	PS_CIRCLE    = 14
	PS_CROSS     = 15
	PS_SQUARE    = 16
	PSL1         = 17
	PSR1         = 18
	PSL2         = 19
	PSR2         = 20
)

// 控制器类型常量
const (
	DS2_UNKNOWN     = 0x00
	DS2_DUAL_SHOCK  = 0x01
	DS2_GUITAR_HERO = 0x02
	DS2_DUAL_SHOCK2 = 0x03
)

// 时序常数 (单位: 微秒)
const (
	CTRL_CLK        = 10
	CTRL_CLK_HIGH   = 10
	CTRL_BYTE_DELAY = 16
)

var (
	// 配置指令序列 (包内私有)
	enterConfig   = []byte{0x01, COMMAND_CONFIG, 0x00, 0x01, 0x00}
	setMode       = []byte{0x01, COMMAND_SET_MODE, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00}
	setBytesLarge = []byte{0x01, COMMAND_SET_PRESSURES, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00}
	exitConfig    = []byte{0x01, COMMAND_CONFIG, 0x00, 0x00, HANDSHAKE_ACK, HANDSHAKE_ACK, HANDSHAKE_ACK, HANDSHAKE_ACK, HANDSHAKE_ACK}
	enableRumble  = []byte{0x01, COMMAND_SETUP_RUMBLE, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}
	typeRead      = []byte{0x01, COMMAND_QUERY_TYPE, 0x00, HANDSHAKE_ACK, HANDSHAKE_ACK, HANDSHAKE_ACK, HANDSHAKE_ACK, HANDSHAKE_ACK, HANDSHAKE_ACK}

	dWord  = [9]byte{0x01, COMMAND_READ, 0, 0, 0, 0, 0, 0, 0}
	dWord2 = [12]byte{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}
)

type PlayStation struct {
	datPin, cmdPin, attPin, clkPin machine.Pin

	ps2Data        [21]byte
	buttons        uint16
	lastButtons    uint16
	readDelayMS    uint32
	controllerType byte
	lastReadCycle  uint32
	enRumble       bool
	enPressures    bool
}

// NewPlayStation 初始化控制器并设置引脚
func NewPlayStation(dat, cmd, att, clk machine.Pin) *PlayStation {
	dat.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	cmd.Configure(machine.PinConfig{Mode: machine.PinOutput})
	att.Configure(machine.PinConfig{Mode: machine.PinOutput})
	clk.Configure(machine.PinConfig{Mode: machine.PinOutput})

	p := &PlayStation{
		datPin:        dat,
		cmdPin:        cmd,
		attPin:        att,
		clkPin:        clk,
		readDelayMS:   1,
		lastReadCycle: dwt.Get(),
	}

	p.cmdPin.High()
	p.clkPin.High()
	p.attPin.High()

	dwt.DelayUs(10000) // 10ms 等待接收器稳定
	return p
}

// gamepadShiftInOut 核心位交换函数 (模拟 SPI Mode 3)
func (p *PlayStation) gamepadShiftInOut(command byte) byte {
	var res byte = 0
	for i := uint8(0); i < 8; i++ {
		if (command & (1 << i)) != 0 {
			p.cmdPin.High()
		} else {
			p.cmdPin.Low()
		}
		p.clkPin.Low()
		dwt.DelayUs(CTRL_CLK)

		if p.datPin.Get() {
			res |= 1 << i
		}
		p.clkPin.High()
		dwt.DelayUs(CTRL_CLK_HIGH)
	}
	p.cmdPin.High()
	dwt.DelayUs(CTRL_BYTE_DELAY)
	return res
}

// sendCommand 发送完整的命令包
func (p *PlayStation) sendCommand(cmd []byte) {
	p.attPin.Low()
	dwt.DelayUs(CTRL_BYTE_DELAY)

	for _, b := range cmd {
		p.gamepadShiftInOut(b)
	}

	p.attPin.High()
	dwt.DelayUs(p.readDelayMS * 1000)
}

// reconfigGamepad 重置手柄到红灯类比模式
func (p *PlayStation) reconfigGamepad() {
	p.sendCommand(enterConfig)
	p.sendCommand(setMode)
	if p.enRumble {
		p.sendCommand(enableRumble)
	}
	if p.enPressures {
		p.sendCommand(setBytesLarge)
	}
	p.sendCommand(exitConfig)
}

// ReadGamepad 读取手柄状态及控制电机
func (p *PlayStation) ReadGamepad(motor1 bool, motor2 byte) bool {
	now := dwt.Get()
	elapsedUs := dwt.CyclesToMicros(now - p.lastReadCycle)

	if elapsedUs > 1500000 {
		p.reconfigGamepad()
	}

	if elapsedUs < p.readDelayMS*1000 {
		dwt.DelayUs(p.readDelayMS*1000 - uint32(elapsedUs))
	}

	if motor2 != 0x00 {
		motor2 = byte(0x40 + (uint32(motor2)*0xBF)/255)
	}

	m1 := byte(0x00)
	if motor1 {
		m1 = 0xFF
	}

	dWord[3] = m1
	dWord[4] = motor2

	for retryCnt := 0; retryCnt < 5; retryCnt++ {
		p.cmdPin.High()
		p.clkPin.High()
		p.attPin.Low()
		dwt.DelayUs(CTRL_BYTE_DELAY)

		for i := 0; i < 9; i++ {
			p.ps2Data[i] = p.gamepadShiftInOut(dWord[i])
		}

		if p.ps2Data[1] == MODE_PRESSURE {
			for i := 0; i < 12; i++ {
				p.ps2Data[i+9] = p.gamepadShiftInOut(dWord2[i])
			}
		}

		p.attPin.High()

		if (p.ps2Data[1] & ID_MASK) == ID_CONFIGURED {
			break
		}

		p.reconfigGamepad()
		dwt.DelayUs(p.readDelayMS * 1000)
	}

	if (p.ps2Data[1] & ID_MASK) != ID_CONFIGURED {
		if p.readDelayMS < 10 {
			p.readDelayMS++
		}
	}

	p.lastButtons = p.buttons
	p.buttons = (uint16(p.ps2Data[4]) << 8) | uint16(p.ps2Data[3])
	p.lastReadCycle = dwt.Get()

	return (p.ps2Data[1] & ID_MASK) == ID_CONFIGURED
}

// ConfigGamepad 完成握手并切换到红灯模式
func (p *PlayStation) ConfigGamepad(pressures, rumble bool) int {
	var temp [9]byte
	p.cmdPin.High()
	p.clkPin.High()

	p.ReadGamepad(false, 0)
	p.ReadGamepad(false, 0)

	// 校验初始 ID
	id := p.ps2Data[1]
	if id != MODE_DIGITAL && id != 0x42 && id != MODE_ANALOG && id != MODE_PRESSURE {
		return 1
	}

	p.readDelayMS = 1
	for y := 0; y <= 10; y++ {
		p.sendCommand(enterConfig)
		dwt.DelayUs(CTRL_BYTE_DELAY)
		p.cmdPin.High()
		p.clkPin.High()
		p.attPin.Low()
		dwt.DelayUs(CTRL_BYTE_DELAY)
		for i := 0; i < 9; i++ {
			temp[i] = p.gamepadShiftInOut(typeRead[i])
		}
		p.attPin.High()

		p.controllerType = temp[3]
		p.sendCommand(setMode)
		if rumble {
			p.sendCommand(enableRumble)
			p.enRumble = true
		}
		if pressures {
			p.sendCommand(setBytesLarge)
			p.enPressures = true
		}
		p.sendCommand(exitConfig)

		p.ReadGamepad(false, 0)
		if (p.ps2Data[1] & ID_MASK) == ID_CONFIGURED {
			break
		}
		if y == 10 {
			return 2 // 配置失败
		}
		p.readDelayMS++
	}
	return 0
}

// Button 返回按键是否正被按下
func (p *PlayStation) Button(button uint16) bool {
	return (^p.buttons & button) != 0
}

// ButtonPressed 返回按键是否在那一瞬间被“刚按下”
func (p *PlayStation) ButtonPressed(button uint16) bool {
	return ((p.lastButtons^p.buttons)&button) != 0 && p.Button(button)
}

// ButtonReleased 返回按键是否在那一瞬间被“刚松开”
func (p *PlayStation) ButtonReleased(button uint16) bool {
	return ((p.lastButtons^p.buttons)&button) != 0 && !p.Button(button)
}

// Analog 返回指定轴的模拟值 (0-255)
func (p *PlayStation) Analog(button byte) byte {
	return p.ps2Data[button]
}

// GetControllerType 获取控制器类型名称
func (p *PlayStation) GetControllerType() string {
	switch p.controllerType {
	case DS2_DUAL_SHOCK2:
		return "DualShock2"
	case DS2_GUITAR_HERO:
		return "GuitarHero"
	case 0x0C: // 某些 DualShock1 的 ID
		return "DualShock"
	default:
		return "Unknown"
	}
}

// GetStick 归一化摇杆数值 (-100 ~ +100)
func (p *PlayStation) GetStick(button byte) int16 {
	if (p.ps2Data[1] & ID_MASK) != ID_CONFIGURED {
		return 0
	}

	val := p.Analog(button)
	if val > 118 && val < 138 {
		return 0
	}
	return int16((int(val) - 128) * 100 / 128)
}

func hex(b byte) string {
	const table = "0123456789ABCDEF"
	return string([]byte{table[b>>4], table[b&0x0F]})
}
