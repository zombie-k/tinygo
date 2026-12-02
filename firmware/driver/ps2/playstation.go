//go:build tinygo

package ps2

import (
	"machine"

	"github.com/zombie-k/tinygo/firmware/driver/dwt"
)

// https://github.com/madsci1016/Arduino-PS2X

// ==========================================
// PS2 驱动逻辑
// ==========================================

// 手柄模式
const (
	MODE_DIGITAL  = 0x41 // 数字模式（绿灯模式） (ID: 0x41, 数据长度 3 字节)
	MODE_ANALOG   = 0x73 // 摇杆模式（红灯模式）(ID: 0x73, 数据长度 9 字节)
	MODE_PRESSURE = 0x79 // 压力感应模式 (ID: 0x79, 数据长度 21 字节)
)

// PlayStation Buttons (数字按键)
const (
	PSB_SELECT    = 0x0001
	PSB_L3        = 0x0002
	PSB_R3        = 0x0004
	PSB_START     = 0x0008
	PSB_PAD_UP    = 0x0010
	PSB_PAD_RIGHT = 0x0020
	PSB_PAD_DOWN  = 0x0040
	PSB_PAD_LEFT  = 0x0080
	PSB_L2        = 0x0100
	PSB_R2        = 0x0200
	PSB_L1        = 0x0400
	PSB_R1        = 0x0800
	PSB_TRIANGLE  = 0x1000 // 绿色 三角形
	PSB_CIRCLE    = 0x2000 // 红色 圆形
	PSB_CROSS     = 0x4000 // 蓝色 叉号 (X)
	PSB_SQUARE    = 0x8000 // 粉色 正方形
)

// PlayStation Sticks (摇杆通道)
const (
	// 对应 ps2data 数组中的索引，读取 0-255 的模拟值。
	PSS_RX = 5 // 右摇杆 X轴 (左右)
	PSS_RY = 6 // 右摇杆 Y轴 (上下)
	PSS_LX = 7 // 左摇杆 X轴 (左右)
	PSS_LY = 8 // 左摇杆 Y轴 (上下)
)

// PlayStation Pressure (按键压力感应)
// 仅在 0x79 模式（压力感应模式）下有效，返回按键被按下的力度 (0-255)
const (
	PS_PAD_RIGHT = 9
	PS_PAD_LEFT  = 10
	PS_PAD_UP    = 11
	PS_PAD_DOWN  = 12
	PS_TRIANGLE  = 13
	PS_CIRCLE    = 14
	PS_CROSS     = 15
	PS_SQUARE    = 16
	PS_L1        = 17
	PS_R1        = 18
	PS_L2        = 19
	PS_R2        = 20
)

// --- 控制器类型（Arduino readType() 的返回码，不是 type_read 的 raw 字节）---
// raw：0x03=DS2，0x01=DS/Guitar，0x0C=无线 DS。见 GetControllerType。
const (
	DS2_UNKNOWN     = 0x00
	DS2_DUAL_SHOCK  = 0x01
	DS2_GUITAR_HERO = 0x02
	DS2_DUAL_SHOCK2 = 0x03
)

// 手柄通讯指令常量
const (
	COMMAND_READ          byte = 0x42 // 读取数据 (Data Read)
	COMMAND_CONFIG        byte = 0x43 // 配置模式 (Enter/Exit Config Mode)
	COMMAND_SET_MODE      byte = 0x44 // 模式切换 (Set Mode: Analog/Digital)
	COMMAND_QUERY_TYPE    byte = 0x45 // 查询手柄 ID/类型 (Query Controller Type)
	COMMAND_SETUP_RUMBLE  byte = 0x4D // 配置震动电机映射 (Setup Rumble/Motors)
	COMMAND_SET_PRESSURES byte = 0x4F // 开启/配置压力感应 (Set Pressures Configuration)
)

// 时序常数 (单位: 微秒)
const (
	//CTRL_CLK        = 5
	//CTRL_CLK_HIGH   = 5
	//CTRL_BYTE_DELAY = 4

	CTRL_CLK        = 20
	CTRL_CLK_HIGH   = 20
	CTRL_BYTE_DELAY = 16
)

var (
	// 配置指令序列
	enter_config    = []byte{0x01, COMMAND_CONFIG, 0x00, 0x01, 0x00}
	set_mode        = []byte{0x01, COMMAND_SET_MODE, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00}
	set_bytes_large = []byte{0x01, COMMAND_SET_PRESSURES, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00}
	exit_config     = []byte{0x01, COMMAND_CONFIG, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
	// Arduino-PS2X: {0x01,0x4D,0x00,0x00,0x01} — 必须 5 字节，多发会干扰配置
	enable_rumble = []byte{0x01, COMMAND_SETUP_RUMBLE, 0x00, 0x00, 0x01}
	type_read     = []byte{0x01, COMMAND_QUERY_TYPE, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
)

const DEBUG = false

type PlayStation struct {
	dat, cmd, att, clk machine.Pin

	ps2data        [21]byte
	ButtonState    // 内嵌：Down/Pressed/Released；ReadGamepad 里 apply 原始按键字
	readDelayMs    uint32
	controllerType byte
	lastReadCycle  uint32
	enRumble       bool
	enPressures    bool
}

// NewPlayStation 初始化控制器并设置引脚
func NewPlayStation(clk, att, cmd, dat machine.Pin) *PlayStation {
	dat.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	cmd.Configure(machine.PinConfig{Mode: machine.PinOutput})
	att.Configure(machine.PinConfig{Mode: machine.PinOutput})
	clk.Configure(machine.PinConfig{Mode: machine.PinOutput})

	p := &PlayStation{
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

	dwt.DelayUs(10000) // 10ms 等待接收器稳定
	return p
}

// gamepad_shiftinout 核心位交换函数 (模拟 SPI Mode 3)
func (p *PlayStation) gamepad_shiftinout(command byte) byte {
	var res byte = 0
	for i := uint8(0); i < 8; i++ {
		// 设置 CMD 位
		if (command & (1 << i)) != 0 {
			p.cmd.High()
		} else {
			p.cmd.Low()
		}
		p.clk.Low() // 下降沿开始
		dwt.DelayUs(CTRL_CLK)

		// 采样 DAT 位
		if p.dat.Get() {
			res |= 1 << i
		}
		p.clk.High() // 上升沿结束
		dwt.DelayUs(CTRL_CLK_HIGH)
	}
	p.cmd.High()
	dwt.DelayUs(CTRL_BYTE_DELAY)
	return res
}

// send_command 发送完整的命令包
func (p *PlayStation) send_command(cmd []byte) {
	p.att.Low()
	dwt.DelayUs(CTRL_BYTE_DELAY)

	for _, b := range cmd {
		p.gamepad_shiftinout(b)
	}

	p.att.High()
	dwt.DelayUs(p.readDelayMs * 1000)
}

// reconfig_gamepad 重置手柄到红灯类比模式
func (p *PlayStation) reconfig_gamepad() {
	p.send_command(enter_config)
	p.send_command(set_mode)
	if p.enRumble {
		p.send_command(enable_rumble)
	}
	if p.enPressures {
		p.send_command(set_bytes_large)
	}
	p.send_command(exit_config)
}

// ReadGamepad 读取手柄状态及控制电机
func (p *PlayStation) ReadGamepad(motor1 bool, motor2 byte) bool {
	now := dwt.Get()
	elapsedUs := dwt.CyclesToMicros(now - p.lastReadCycle)

	// 1.5秒超时逻辑：如果太久没读，手柄可能断连或休眠
	if elapsedUs > 1500000 {
		p.reconfig_gamepad()
	}

	// 强制读取间隔 (默认 1ms)
	if elapsedUs < p.readDelayMs*1000 {
		dwt.DelayUs(p.readDelayMs*1000 - uint32(elapsedUs))
	}

	// 电机数值转换 (0-255 -> 0x40-0xFF)
	if motor2 != 0x00 {
		motor2 = byte(0x40 + (uint32(motor2)*0xBF)/255)
	}

	m1 := byte(0x00)
	if motor1 {
		m1 = 0xFF // 小电机：非 0 即开；用 0xFF（Arduino 源码写 bool→1，多数接收器两者皆可）
	}

	// 与 PS2X 一致：读包命令放在栈上，避免包级全局被多实例踩踏
	dword := [9]byte{0x01, COMMAND_READ, 0, m1, motor2, 0, 0, 0, 0}
	var dword2 [12]byte

	for retryCnt := 0; retryCnt < 5; retryCnt++ {
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(CTRL_BYTE_DELAY)

		for i := 0; i < 9; i++ {
			p.ps2data[i] = p.gamepad_shiftinout(dword[i])
		}

		// 如果手柄处于压力感应模式 (0x79)，读取剩余 12 字节数据
		if p.ps2data[1] == MODE_PRESSURE {
			for i := 0; i < 12; i++ {
				p.ps2data[i+9] = p.gamepad_shiftinout(dword2[i])
			}
		}

		p.att.High()

		// 数据校验：如果 ID 是 0x7X 开头说明是有效的通讯包
		if (p.ps2data[1] & 0xF0) == 0x70 {
			break
		}

		p.reconfig_gamepad()
		dwt.DelayUs(p.readDelayMs * 1000)
	}

	// 通讯不稳时自动增加延迟
	if (p.ps2data[1] & 0xF0) != 0x70 {
		if p.readDelayMs < 10 {
			p.readDelayMs++
		}
	}

	// 合并按键数据字节（低有效）；首包只建基线，不产生边沿
	p.apply((uint16(p.ps2data[4]) << 8) | uint16(p.ps2data[3]))
	p.lastReadCycle = dwt.Get()

	if DEBUG {
		print("] Recv: [ ")
		for i := 0; i < 9; i++ {
			print(hex(p.ps2data[i]), " ")
		}
		println("]")
	}

	return (p.ps2data[1] & 0xF0) == 0x70
}

// ConfigGamepad 完成握手并切换到红灯模式
func (p *PlayStation) ConfigGamepad(pressures, rumble bool) int {
	var temp [9]byte
	p.cmd.High()
	p.clk.High()

	p.ReadGamepad(false, 0)
	p.ReadGamepad(false, 0)

	// 如果握手 ID 不对，返回 1 (未发现手柄)
	if p.ps2data[1] != MODE_DIGITAL && p.ps2data[1] != 0x42 && p.ps2data[1] != MODE_ANALOG && p.ps2data[1] != MODE_PRESSURE {
		return 1
	}

	p.readDelayMs = 1
	for y := 0; y <= 10; y++ {
		p.send_command(enter_config)
		dwt.DelayUs(CTRL_BYTE_DELAY)
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(CTRL_BYTE_DELAY)
		for i := 0; i < 9; i++ {
			temp[i] = p.gamepad_shiftinout(type_read[i])
		}
		p.att.High()

		p.controllerType = temp[3]
		p.send_command(set_mode)
		if rumble {
			p.send_command(enable_rumble)
			p.enRumble = true
		}
		if pressures {
			p.send_command(set_bytes_large)
			p.enPressures = true
		}
		p.send_command(exit_config)

		p.ReadGamepad(false, 0)
		// 对齐 PS2X：开 pressures 必须进 0x79；仅模拟则 0x73 即可
		if pressures {
			if p.ps2data[1] == MODE_PRESSURE {
				break
			}
			if p.ps2data[1] == MODE_ANALOG {
				return 3 // 进了模拟但压力模式未开
			}
		} else if p.ps2data[1] == MODE_ANALOG || p.ps2data[1] == MODE_PRESSURE {
			break
		}
		if y == 10 {
			return 2 // 配置失败
		}
		p.readDelayMs++
	}
	return 0
}

// Analog 返回指定轴的模拟值 (0-255)
// 常量使用 PSS_LX, PSS_LY, PSS_RX, PSS_RY, 以及压力按键常量 PS_ 开头
func (p *PlayStation) Analog(button byte) byte {
	return p.ps2data[button]
}

// GetControllerType 获取控制器类型名称。
// 依据 Arduino-PS2X readType()：用 type_read 返回的 raw controller_type（非 DS2_* 返回码）。
func (p *PlayStation) GetControllerType() string {
	switch p.controllerType {
	case 0x03:
		return "DualShock2"
	case 0x0C:
		return "DualShockWireless" // 2.4G 无线 DS
	case 0x01:
		// PS2X：mode==0x42 时另论；多数有线 DS 也报 0x01
		if p.ps2data[1] == 0x42 {
			return "GuitarHero"
		}
		return "DualShock"
	default:
		return "Unknown"
	}
}

// GetStick 归一化摇杆数值：原始 0~255 → 约 -90~+90，中位死区。
func (p *PlayStation) GetStick(button byte) int16 {
	// 校验 ID：只有进入类比/压力模式（0x73, 0x79等），数据才有效
	if (p.ps2data[1] & 0xF0) != 0x70 {
		return 0
	}

	val := p.Analog(button)
	// 死区：中间 128 附近 (118-138) 视为 0
	if val > 118 && val < 138 {
		return 0
	}
	return int16((int(val) - 128) * 90 / 128)
}

func hex(b byte) string {
	const table = "0123456789ABCDEF"
	return string([]byte{table[b>>4], table[b&0x0F]})
}

// ReadGamepadFast 是主循环 50ms 快读：无震动、沿用 bak 已测 ReadGamepad 时序。
func (p *PlayStation) ReadGamepadFast() bool {
	return p.ReadGamepad(false, 0)
}

// Probe 执行轻量级 0x42 探测（最多 2 次 9 字节读取，总计约 7ms，不做重配与长退避），
// 用于离线恢复路径先确认接收机有有效模式 ID 应答，再决定是否运行完整的 ConfigGamepad。
func (p *PlayStation) Probe() bool {
	dword := [9]byte{0x01, COMMAND_READ, 0, 0, 0, 0, 0, 0, 0}
	for attempt := 0; attempt < 2; attempt++ {
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(CTRL_BYTE_DELAY)
		for i := 0; i < 9; i++ {
			p.ps2data[i] = p.gamepad_shiftinout(dword[i])
		}
		p.att.High()
		id := p.ps2data[1]
		if id == MODE_DIGITAL || id == 0x42 || id == MODE_ANALOG || id == MODE_PRESSURE {
			return true
		}
		if attempt == 0 {
			dwt.DelayUs(1000)
		}
	}
	return false
}

// Reconfigure 再次握手到红灯模拟模式；返回码与 ConfigGamepad 相同。
// 先复位 readDelayMs 为 1，避免此前离线累计的退避延迟拖长前两次探针。
func (p *PlayStation) Reconfigure() int {
	p.readDelayMs = 1
	return p.ConfigGamepad(false, false)
}
