// Package remote 以软件位操作（bit-bang）方式驱动 PlayStation 2（DualShock /
// DualShock 2）手柄接收器。
//
// 协议参考 Arduino-PS2X。电气上接近 SPI Mode 3（时钟空闲为高），但由 GPIO
// 手工产生时序：
//   - ATTN（片选）拉低选中手柄，一次传输期间保持低，传输结束拉高；
//   - CLK 由主机产生；每位先拉低时钟、延时稳定，再采样 DAT，最后拉高时钟；
//   - CMD 主机逐位发送（LSB 先出），DAT 从机逐位返回（LSB 先入）；
//   - 每次传输 9 字节：字节 0 固定 0x01，字节 1 为命令，字节 2 为 0x00，
//     其后为参数或返回数据。
//
// 命令字：
//
//	0x42 读取数据：返回 ID、按键位图、摇杆/压力数据；
//	0x43 进入/退出配置模式：参数 0x01 进入；退出时参数 0x00 后跟 5 个 0x5A；
//	0x44 设置模式：参数 0x01 切模拟/压力模式，0x00 切数字模式；
//	0x45 查询手柄类型：返回类型 ID（如 0x03=DualShock2、0x0C=DualShock）；
//	0x4D 配置震动电机映射：0x00 0x01 0xFF...；
//	0x4F 配置压力感应：0xFF 0xFF 0x03 0x00 0x00 0x00，读回 21 字节数据。
//
// 读回的模式 ID（ps2data[1]）常见为 0x41（数字/绿灯）、0x73（模拟/红灯）、
// 0x79（压力感应）。ID 高半字节为 0x7 表示数据包有效，模拟量只在 0x73/0x79
// 模式下有意义。
//
// 按键位为低电平有效：返回的 16 位掩码中 0 表示按下，因此查询时用
// ^buttons & mask。ButtonPressed/Released 用“本次 ^ 上次”检测边沿，可识别
// “刚按下/刚松开”，按下沿只在两次读取之间出现一次。
//
// 初始化/恢复：上电或断连后发送 0x43 进入配置、0x44 切模拟、可选 0x4D/0x4F，
// 再发 0x43 退出配置完成握手。读取时若 ID 不合法会自动重配并重试；超过 1.5 秒
// 未读取（手柄休眠/断连）也会重配；通讯不稳时自适应增大读取间隔（最高 10ms）。
package remote

import (
	"github.com/zombie-k/tinygo/pkg/dwt"
	"machine"
)

/*
================================================================================
PS2 读包布局与位序（0x42 读取，9 字节）
================================================================================
字节  含义                 说明
0     0x01                 固定起始
1     ID                   0x41 数字 / 0x73 模拟 / 0x79 压力；高半字节 0x7 表示有效
2     0x5A                 固定
3     按键低 8 位          bit=0 表示按下（低有效）
4     按键高 8 位          与字节 3 拼成 16 位 buttons
5     RX（右摇杆 X）       0..255，中心约 128
6     RY（右摇杆 Y）       0..255，中心约 128
7     LX（左摇杆 X）       0..255，中心约 128
8     LY（左摇杆 Y）       0..255，中心约 128
--------------------------------------------------------------------------------
位序：CMD 主机 LSB 先发，DAT 从机 LSB 先收；CLK 空闲高，下降沿后采样。
按键：Button() = (^buttons & mask) != 0；Pressed = 本次^上次 且 本次按下。
================================================================================
*/

// https://github.com/madsci1016/Arduino-PS2X

// ==========================================
// PS2 驱动逻辑
// ==========================================

// 手柄模式（读回的数据包 ID，位于 ps2data[1]）
const (
	ModeDigital  = 0x41 // 数字模式（绿灯模式） (ID: 0x41, 数据长度 3 字节)
	ModeAnalog   = 0x73 // 摇杆模式（红灯模式）(ID: 0x73, 数据长度 9 字节)
	ModePressure = 0x79 // 压力感应模式 (ID: 0x79, 数据长度 21 字节)
)

// PlayStation Buttons (数字按键)
//
// 16 位掩码由读回字节 3（低 8 位）和字节 4（高 8 位）拼成。按键为低电平有效：
// 掩码中对应位为 0 表示按下，因此 Button() 内部先取反再判断。
// 这些常量可直接传给 Button/ButtonPressed/ButtonReleased，也可用按位或组合。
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
//
// 常量值直接对应 ps2data 数组中的索引，读取 0-255 的模拟值；中位约 128。
// 9 字节数据包中：字节 5/6 为右摇杆 X/Y，字节 7/8 为左摇杆 X/Y。
// 注意不同型号手柄的轴顺序可能不同，可用 Analog/GetStick 逐个验证。
const (
	// 对应 ps2data 数组中的索引，读取 0-255 的模拟值。
	PSS_RX = 5 // 右摇杆 X轴 (左右)
	PSS_RY = 6 // 右摇杆 Y轴 (上下)
	PSS_LX = 7 // 左摇杆 X轴 (左右)
	PSS_LY = 8 // 左摇杆 Y轴 (上下)
)

// PlayStation Pressure (按键压力感应)
// 仅在 0x79 模式（压力感应模式）下有效，返回按键被按下的力度 (0-255)
//
// 索引对应 21 字节响应包中的位置：前 9 字节与普通模式相同，后 12 字节依次为
// 各按键压力值。0 表示未按或压力为 0，255 表示最大压力。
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

// --- 控制器类型常量 ---
// 由 0x45 查询命令返回的类型 ID（响应包第 4 字节），用于识别手柄型号。
const (
	DS2_Unknown    = 0x00
	DS2_DualShock  = 0x01
	DS2_GuitarHero = 0x02
	DS2_DualShock2 = 0x03
)

// 手柄通讯指令常量（位于每次传输的第 2 个字节，即包内 offset 1）
const (
	CommandRead         byte = 0x42 // 读取数据 (Data Read)
	CommandConfig       byte = 0x43 // 配置模式 (Enter/Exit Config Mode)
	CommandSetMode      byte = 0x44 // 模式切换 (Set Mode: Analog/Digital)
	CommandQueryType    byte = 0x45 // 查询手柄 ID/类型 (Query Controller Type)
	CommandSetupRumble  byte = 0x4D // 配置震动电机映射 (Setup Rumble/Motors)
	CommandSetPressures byte = 0x4F // 开启/配置压力感应 (Set Pressures Configuration)
)

// 时序常数 (单位: 微秒)
//
// 位操作时序：每位的低电平和高电平各保持 CTRL_CLK/CTRL_CLK_HIGH 微秒
// （20µs 半周期 → 25kHz 时钟），字节之间额外等待 CTRL_BYTE_DELAY。
// 原版 Arduino-PS2X 使用 5/5/4µs（注释掉的值），在长导线、3.3V/5V 电平转换
// 或较慢的接收器上容易出错；这里放慢到 20µs，牺牲吞吐（每字节约 0.3ms）
// 换取兼容性。读取一帧 9 字节约 3ms，足以满足 50Hz 控制循环。
const (
	//CTRL_CLK        = 5
	//CTRL_CLK_HIGH   = 5
	//CTRL_BYTE_DELAY = 4

	CTRL_CLK        = 20
	CTRL_CLK_HIGH   = 20
	CTRL_BYTE_DELAY = 16
)

// 配置指令序列（每条都是完整的 9 字节传输：0x01 + 命令 + 0x00 + 参数）。
// 0x5A 是占位/取消字节，手柄要求这些位置填入固定值。
var (
	// 配置指令序列
	enter_config    = []byte{0x01, CommandConfig, 0x00, 0x01, 0x00}
	set_mode        = []byte{0x01, CommandSetMode, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00}
	set_bytes_large = []byte{0x01, CommandSetPressures, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00}
	exit_config     = []byte{0x01, CommandConfig, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
	enable_rumble   = []byte{0x01, CommandSetupRumble, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}
	type_read       = []byte{0x01, CommandQueryType, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}

	// 读取命令模板：字节 3/4 在 ReadGamepad 中填入两个震动电机强度。
	dword = [9]byte{0x01, CommandRead, 0, 0, 0, 0, 0, 0, 0}
	// 压力感应模式下追加的 12 个字节，内容无意义（只用于产生时钟读回数据）。
	dword2 = [12]byte{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}
)

// Debug 为 true 时在每次读取后打印 9 字节原始数据，用于排查协议/接线问题。
const Debug = false

// PlayStation 保存引脚、最近一次读数和通讯状态。
type PlayStation struct {
	dat, cmd, att, clk machine.Pin

	// ps2data 保存最近一次完整响应：普通/模拟模式用前 9 字节，
	// 压力感应模式用全部 21 字节。
	ps2data        [21]byte
	buttons        uint16 // 当前按键掩码（低电平有效，0=按下）
	lastButtons    uint16 // 上一次读取的按键掩码，用于边沿检测
	readDelayMs    uint32 // 两次读取的最小间隔（ms），通讯不稳时自适应增大
	controllerType byte   // 0x45 命令查询到的手柄类型 ID
	lastReadCycle  uint32 // 上次读取完成时的 DWT 周期数，用于计算间隔/超时
	enRumble       bool   // 是否已启用震动电机配置
	enPressures    bool   // 是否已启用压力感应配置
}

// NewPlayStation 初始化控制器并设置引脚。
//
// 引脚方向：DAT 为手柄→主机，配置为带上拉输入（接收器输出为开漏/需要上拉）；
// CMD、ATT、CLK 为主机→手柄，配置为输出。空闲时三线均为高电平
// （CLK 空闲高对应 SPI Mode 3），上电后等待 10ms 让接收器稳定再开始握手。
// 读取间隔初始化为 1ms（约 1kHz 上限，实际受传输时间限制）。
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

// gamepad_shiftinout 核心位交换函数 (模拟 SPI Mode 3)：同时发送 1 字节并接收 1 字节。
//
// 每位的时序（LSB 先发/先收）：
//  1. 把命令的当前位放到 CMD 上；
//  2. CLK 拉低（下降沿），等待 CTRL_CLK，让从机在下降沿后更新 DAT；
//  3. 读取 DAT 当前电平，作为应答的对应位（从机数据在时钟低电平期间有效）；
//  4. CLK 拉高（上升沿），等待 CTRL_CLK_HIGH，结束该位。
//
// 一个字节结束后 CMD 回到空闲高电平，并等待 CTRL_BYTE_DELAY 再处理下一字节。
// 返回值为按 LSB 顺序拼装的从机数据。
func (p *PlayStation) gamepad_shiftinout(command byte) byte {
	var res byte = 0
	for i := uint8(0); i < 8; i++ {
		// 设置 CMD 位（LSB first）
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
	p.cmd.High() // 字节间 CMD 空闲高电平
	dwt.DelayUs(CTRL_BYTE_DELAY)
	return res
}

// send_command 发送完整的命令包：拉低 ATTN 选中手柄，逐字节移入命令
// （同时移出响应），最后拉高 ATTN 结束一帧，并等待读取间隔。
func (p *PlayStation) send_command(cmd []byte) {
	p.att.Low()
	dwt.DelayUs(CTRL_BYTE_DELAY)

	for _, b := range cmd {
		p.gamepad_shiftinout(b)
	}

	p.att.High()
	dwt.DelayUs(p.readDelayMs * 1000)
}

// reconfig_gamepad 重置手柄到红灯类比模式。
//
// 标准握手序列：进入配置模式 → 切换模拟模式 → （可选）启用震动 →
// （可选）启用压力感应 → 退出配置模式（参数 0x00 + 0x5A 取消字节）。
// 手柄初始化后或断连重连后调用即可恢复可读状态。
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

// ReadGamepad 读取手柄状态及控制电机。
//
// 参数：motor1 控制小震动电机（bool，开/关）；motor2 控制大震动电机（0-255，
// 0 表示关闭）。两个电机映射写入读取命令的字节 3/4。
//
// 流程与容错：
//  1. 用 DWT 计算距上次读取的时间。超过 1.5s 说明手柄可能休眠或断连，先重配；
//     不足 readDelayMs 时补足等待（两次读取必须有最小间隔）。
//  2. 大电机强度做非线性映射：手柄只响应 0x40 以上的值，因此把 1-255 线性
//     映射到 0x40-0xFF（0x40 + v*0xBF/255）；小电机只有开(0xFF)/关(0x00)。
//  3. 最多重试 5 次发送 0x42 读取包。响应第 2 字节为模式 ID：高半字节为 0x7
//     （0x73/0x79）才算有效。压力感应模式下再补读 12 字节（共 21 字节）。
//  4. 失败时重新握手并等待，仍失败则自适应增大 readDelayMs（最大 10ms），
//     下次读取更慢但更稳。
//  5. 保存上一次按键掩码后，用字节 3（低 8 位）+ 字节 4（高 8 位）更新当前
//     按键掩码，并记录本次读取时刻。
//
// 返回 true 表示本次通讯包有效；false 时 ps2data 内容不可信，调用方应忽略。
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

	// 电机数值转换 (0-255 -> 0x40-0xFF)：大震动电机在 0x40 以下不转动
	if motor2 != 0x00 {
		motor2 = byte(0x40 + (uint32(motor2)*0xBF)/255)
	}

	m1 := byte(0x00)
	if motor1 {
		m1 = 0xFF
	}

	dword[3] = m1
	dword[4] = motor2

	for retryCnt := 0; retryCnt < 5; retryCnt++ {
		// 每次尝试前把 CMD/CLK 置空闲高，再拉低 ATTN 发起一帧
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(CTRL_BYTE_DELAY)

		for i := 0; i < 9; i++ {
			p.ps2data[i] = p.gamepad_shiftinout(dword[i])
		}

		// 如果手柄处于压力感应模式 (0x79)，读取剩余 12 字节数据
		if p.ps2data[1] == ModePressure {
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

	// 通讯不稳时自动增加延迟（自适应节流，最高 10ms）
	if (p.ps2data[1] & 0xF0) != 0x70 {
		if p.readDelayMs < 10 {
			p.readDelayMs++
		}
	}

	p.lastButtons = p.buttons
	// 合并按键数据字节：字节 3 为低 8 位，字节 4 为高 8 位（低电平有效）
	p.buttons = (uint16(p.ps2data[4]) << 8) | uint16(p.ps2data[3])
	p.lastReadCycle = dwt.Get()

	if Debug {
		print("] Recv: [ ")
		for i := 0; i < 9; i++ {
			print(hex(p.ps2data[i]), " ")
		}
		println("]")
	}

	return (p.ps2data[1] & 0xF0) == 0x70
}

// ConfigGamepad 完成握手并切换到红灯模式（模拟模式）。
//
// 步骤：
//  1. 先空读两次唤醒/同步通讯（结果丢弃）；
//  2. 检查响应 ID 是否为已知模式（0x41/0x42/0x73/0x79），否则返回 1
//     （未发现手柄，需检查接线/供电）；
//  3. 最多尝试 11 次完整配置：进入配置模式 → 0x45 查询类型并保存 temp[3] →
//     设置模拟模式 → 可选启用震动/压力感应 → 退出配置模式；
//  4. 配置后立即读一帧验证，ID 高半字节为 0x7 即成功返回 0；否则增大
//     readDelayMs 后重试，最后一次仍失败返回 2。
func (p *PlayStation) ConfigGamepad(pressures, rumble bool) int {
	var temp [9]byte
	p.cmd.High()
	p.clk.High()

	p.ReadGamepad(false, 0)
	p.ReadGamepad(false, 0)

	// 如果握手 ID 不对，返回 1 (未发现手柄)
	if p.ps2data[1] != ModeDigital && p.ps2data[1] != 0x42 && p.ps2data[1] != ModeAnalog && p.ps2data[1] != ModePressure {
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
		if (p.ps2data[1] & 0xF0) == 0x70 {
			break
		}
		if y == 10 {
			return 2 // 配置失败
		}
		p.readDelayMs++
	}
	return 0
}

// Button 返回按键是否正被按下。
// 手柄按键为低电平有效，所以先对掩码取反（^），任一目标位为 1 即表示按下；
// button 可以是多个按键的按位或，此时只要其中一个按下就返回 true。
func (p *PlayStation) Button(button uint16) bool {
	return (^p.buttons & button) != 0
}

// ButtonPressed 返回按键是否在那一瞬间被“刚按下”。
// 边沿检测：lastButtons ^ buttons 标出两次读取之间发生变化的位，与目标位
// 相与非零说明目标键状态翻转；再用 Button 确认翻转方向是“按下”。
// 该结果只在本次 ReadGamepad 之后、下一次读取之前为 true，适合做单击触发。
func (p *PlayStation) ButtonPressed(button uint16) bool {
	return ((p.lastButtons^p.buttons)&button) != 0 && p.Button(button)
}

// ButtonReleased 返回按键是否在那一瞬间被“刚松开”。
// 与 ButtonPressed 对称：状态发生翻转且当前已不再按下即为松开沿。
func (p *PlayStation) ButtonReleased(button uint16) bool {
	return ((p.lastButtons^p.buttons)&button) != 0 && !p.Button(button)
}

// Analog 返回指定轴的模拟值 (0-255)。
// 常量使用 PSS_LX, PSS_LY, PSS_RX, PSS_RY, 以及压力按键常量 PS_ 开头。
// 索引直接对应 ps2data 数组；只有在模拟/压力模式（ID 0x73/0x79）下数据才有效，
// 数字模式下这些位置没有意义。
func (p *PlayStation) Analog(button byte) byte {
	return p.ps2data[button]
}

// GetControllerType 获取控制器类型名称。
// 类型 ID 由 ConfigGamepad 中的 0x45 查询命令获得，保存于 controllerType。
// 返回字符串仅用于显示/日志，控制逻辑应使用 ID 常量判断。
func (p *PlayStation) GetControllerType() string {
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

// GetStick 归一化摇杆数值
// 将原始的 0~255 转换为 -100 ~ +100，并处理死区。
//
// 处理步骤：
//  1. 数据包 ID 必须是 0x7X（模拟/压力模式），否则返回 0（失效保护，避免把
//     无效数据当成摇杆输入）；
//  2. 死区：原始值 119..137（中心 128 附近）视为 0，抵消摇杆回中误差和抖动；
//  3. 线性映射：output = (val - 128) * 90 / 128。中位 128→0，最小 0→-90，
//     最大 255→+89。采用 90/128 而不是 100/128，是给摇杆机械极限和整数
//     截断留余量，输出范围略小于满量程；注释中的
//     int16(-100 + (200*int(val))/255) 是另一种映射到 ±100 的写法。
//
// 注意：正负方向取决于手柄轴的定义，若与小车前进/左转方向相反，在调用处取反。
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
	// int16(-100 + (200*int(val))/255)
	// 线性映射公式: (val - 128) / 128 * 100
	return int16((int(val) - 128) * 90 / 128)
}

// hex 把一个字节格式化为两位大写十六进制字符串（不带宽 0x 前缀），
// 供 Debug 模式打印原始数据包时使用。
func hex(b byte) string {
	const table = "0123456789ABCDEF"
	return string([]byte{table[b>>4], table[b&0x0F]})
}
