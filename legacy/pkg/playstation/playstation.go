package remote

/*
import (
	"github.com/zombie-k/tinygo/legacy/pkg/dwt"
	"machine"
)

// ==========================================
// PS2 驱动逻辑 (Golang 风格重构)
// ==========================================

// 手柄通讯指令常量
const (
	CommandRead         = 0x42 // 读取数据 (Data Read)
	CommandConfig       = 0x43 // 配置模式 (Enter/Exit Config Mode)
	CommandSetMode      = 0x44 // 模式切换 (Set Mode: Analog/Digital)
	CommandQueryType    = 0x45 // 查询手柄 ID/类型 (Query Controller Type)
	CommandSetupRumble  = 0x4D // 配置震动电机映射 (Setup Rumble/Motors)
	CommandSetPressures = 0x4F // 开启/配置压力感应 (Set Pressures Configuration)
)

// 手柄模式与状态常量
const (
	ModeDigital  = 0x41 // 数字模式 (ID: 0x41, 数据长度 3 字节)
	ModeAnalog   = 0x73 // 类比模式 (ID: 0x73, 数据长度 9 字节)
	ModePressure = 0x79 // 压力感应模式 (ID: 0x79, 数据长度 21 字节)
	IDMask       = 0xF0 // 用于提取 ID 高 4 位的掩码
	IDConfigured = 0x70 // 手柄处于已配置状态时的 ID 前缀
	HandshakeACK = 0x5A // 成功握手后的响应字节
)

// 【PSB 系列】: PlayStation Buttons (数字按键)
// 只有 0 (按下) 和 1 (松开) 两种状态。
const (
	PSBSelect   = 0x0001
	PSBL3       = 0x0002
	PSBR3       = 0x0004
	PSBStart    = 0x0008
	PSBPadUp    = 0x0010
	PSBPadRight = 0x0020
	PSBPadDown  = 0x0040
	PSBPadLeft  = 0x0080
	PSBL2       = 0x0100
	PSBR2       = 0x0200
	PSBL1       = 0x0400
	PSBR1       = 0x0800
	PSBTriangle = 0x1000 // 绿色 三角形
	PSBCircle   = 0x2000 // 红色 圆形
	PSBCross    = 0x4000 // 蓝色 叉号 (X)
	PSBSquare   = 0x8000 // 粉色 正方形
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
// 仅在 ModePressure 模式下有效，返回按键被按下的力度 (0-255)。
const (
	PSPadRight = 9
	PSPadLeft  = 10
	PSPadUp    = 11
	PSPadDown  = 12
	PSTriangle = 13
	PSCircle   = 14
	PSCross    = 15
	PSSquare   = 16
	PSL1       = 17
	PSR1       = 18
	PSL2       = 19
	PSR2       = 20
)

// 控制器类型常量
const (
	DS2Unknown    = 0x00
	DS2DualShock  = 0x01
	DS2GuitarHero = 0x02
	DS2DualShock2 = 0x03
)

// 时序常数 (单位: 微秒)
const (
	ctrlClk       = 5
	ctrlClkHigh   = 5
	ctrlByteDelay = 4
)

var (
	// 配置指令序列 (包内私有)
	enterConfig   = []byte{0x01, CommandConfig, 0x00, 0x01, 0x00}
	setMode       = []byte{0x01, CommandSetMode, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00}
	setBytesLarge = []byte{0x01, CommandSetPressures, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00}
	exitConfig    = []byte{0x01, CommandConfig, 0x00, 0x00, HandshakeACK, HandshakeACK, HandshakeACK, HandshakeACK, HandshakeACK}
	enableRumble  = []byte{0x01, CommandSetupRumble, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}
	typeRead      = []byte{0x01, CommandQueryType, 0x00, HandshakeACK, HandshakeACK, HandshakeACK, HandshakeACK, HandshakeACK, HandshakeACK}

	dWord  = [9]byte{0x01, CommandRead, 0, 0, 0, 0, 0, 0, 0}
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
		dwt.DelayUs(ctrlClk)

		if p.datPin.Get() {
			res |= 1 << i
		}
		p.clkPin.High()
		dwt.DelayUs(ctrlClkHigh)
	}
	p.cmdPin.High()
	dwt.DelayUs(ctrlByteDelay)
	return res
}

// sendCommand 发送完整的命令包
func (p *PlayStation) sendCommand(cmd []byte) {
	p.attPin.Low()
	dwt.DelayUs(ctrlByteDelay)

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
		dwt.DelayUs(ctrlByteDelay)

		for i := 0; i < 9; i++ {
			p.ps2Data[i] = p.gamepadShiftInOut(dWord[i])
		}

		if p.ps2Data[1] == ModePressure {
			for i := 0; i < 12; i++ {
				p.ps2Data[i+9] = p.gamepadShiftInOut(dWord2[i])
			}
		}

		p.attPin.High()

		if (p.ps2Data[1] & IDMask) == IDConfigured {
			break
		}

		p.reconfigGamepad()
		dwt.DelayUs(p.readDelayMS * 1000)
	}

	if (p.ps2Data[1] & IDMask) != IDConfigured {
		if p.readDelayMS < 10 {
			p.readDelayMS++
		}
	}

	p.lastButtons = p.buttons
	p.buttons = (uint16(p.ps2Data[4]) << 8) | uint16(p.ps2Data[3])
	p.lastReadCycle = dwt.Get()

	return (p.ps2Data[1] & IDMask) == IDConfigured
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
	if id != ModeDigital && id != 0x42 && id != ModeAnalog && id != ModePressure {
		return 1
	}

	p.readDelayMS = 1
	for y := 0; y <= 10; y++ {
		p.sendCommand(enterConfig)
		dwt.DelayUs(ctrlByteDelay)
		p.cmdPin.High()
		p.clkPin.High()
		p.attPin.Low()
		dwt.DelayUs(ctrlByteDelay)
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
		if (p.ps2Data[1] & IDMask) == IDConfigured {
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
	case DS2DualShock2:
		return "DualShock2"
	case DS2GuitarHero:
		return "GuitarHero"
	case 0x0C: // 某些 DualShock1 的 ID
		return "DualShock"
	default:
		return "Unknown"
	}
}

// GetStick 归一化摇杆数值 (-100 ~ +100)
func (p *PlayStation) GetStick(button byte) int16 {
	if (p.ps2Data[1] & IDMask) != IDConfigured {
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


*/
