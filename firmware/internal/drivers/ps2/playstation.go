// Package ps2 通过 PlayStation 1/2 手柄双向串行协议（类 SPI + ATT 片选）读按键与摇杆。
// 硬件：CLK/ATT/CMD 输出、DAT 上拉输入，全部软件位操作。
// 时序：CMD 在 CLK 高电平期间建立，CLK 拉低 20 µs 后采样 DAT，再拉高 20 µs；
// 字节间隔 16 µs，ATT 拉低后也等 16 µs，包间至少 readDelayMs ms，LSB first。
// 快慢路径：ReadGamepadFast 只发一次 0x42，失败不重试不重配；ConfigGamepad/
// Reconfigure 才跑 0x43/0x44/0x45/0x4D/0x4F 完整配置，供上锁等慢路径调用。
// 单位/边界：摇杆 0..255 映射 ±90，按键低有效；坏包保留旧状态，首包只作基线。
// 参考：https://github.com/madsci1016/Arduino-PS2X
package ps2

import (
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2/buttons"
	"machine"
)

// ModeDigital、ModeAnalog、ModePressure 是回复第 1 字节里报告的手柄模式。
const (
	ModeDigital  = 0x41 // 数字（绿灯）模式，3 个数据字节
	ModeAnalog   = 0x73 // 模拟（红灯）模式，9 个数据字节
	ModePressure = 0x79 // 压力感应模式，21 个数据字节
)

// PSB_* 是 PlayStation 数字按键位。线上低有效：位为 0 表示按下；取反由
// buttons 包完成。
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
	PSB_TRIANGLE  = 0x1000 // 绿色三角
	PSB_CIRCLE    = 0x2000 // 红色圆圈
	PSB_CROSS     = 0x4000 // 蓝色叉
	PSB_SQUARE    = 0x8000 // 粉色方块
)

// PSS_RX 等是摇杆在回复缓冲区中的下标，原始范围 0..255，中心约 128。
const (
	PSS_RX = 5 // 右摇杆 X（左右）
	PSS_RY = 6 // 右摇杆 Y（上下）
	PSS_LX = 7 // 左摇杆 X（左右）
	PSS_LY = 8 // 左摇杆 Y（上下）
)

// PS_* 是压力值下标。仅 ModePressure 有效，表示按键受力 0..255。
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

// DS2_* 是 0x45 类型查询报告的手柄类型原始编码。GetControllerType 直接
// 复用这些常量生成名称，两者不会再出现两套映射。
const (
	DS2_Unknown         = 0x00
	DS2_DualShock       = 0x01
	DS2_GuitarHero      = 0x02
	DS2_DualShock2      = 0x03
	DS2_DualShockLegacy = 0x0C // 旧固件/第三方接收器回报的 DualShock 编码
)

// commandRead 等是手柄命令字。
const (
	commandRead         byte = 0x42 // 读取数据
	commandConfig       byte = 0x43 // 进入/退出配置模式
	commandSetMode      byte = 0x44 // 设置模拟/数字模式
	commandQueryType    byte = 0x45 // 查询手柄类型
	commandSetupRumble  byte = 0x4D // 映射震动马达
	commandSetPressures byte = 0x4F // 使能压力上报
)

// 软件时序常量，单位微秒。
const (
	ctrlClk       = 20 // CLK 低电平相
	ctrlClkHigh   = 20 // CLK 高电平相
	ctrlByteDelay = 16 // 字节/整包之间的间隔
)

var (
	// enterConfig：0x01 起始，0x43 进入配置模式，第 4 字节 0x01 为固定魔数。
	enterConfig = []byte{0x01, commandConfig, 0x00, 0x01, 0x00}
	// setMode：0x44 设置模式，第 3 字节 0x01 = 模拟模式，其余为模式掩码。
	setMode = []byte{0x01, commandSetMode, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00}
	// setBytesLarge：0x4F 打开所有按键的压力上报（0xFF 0xFF），0x03=启用。
	setBytesLarge = []byte{0x01, commandSetPressures, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00}
	// exitConfig：0x43 退出配置模式，魔数 0x00 + 五个 0x5A。
	exitConfig = []byte{0x01, commandConfig, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
	// enableRumble：Arduino-PS2X 的 0x4D 包固定 5 字节；多发字节会干扰配置。
	enableRumble = []byte{0x01, commandSetupRumble, 0x00, 0x00, 0x01}
	// typeRead：0x45 查询类型，0x5A 为协议规定的填充字节。
	typeRead = []byte{0x01, commandQueryType, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A}
	// pressureDummy：压力模式下再发 12 个 0 字节，把手柄的附加数据时钟出来。
	pressureDummy = [12]byte{}
)

// PlayStation 是接在四个 GPIO 上的 PS2 手柄。
type PlayStation struct {
	dat, cmd, att, clk machine.Pin

	ps2data        [21]byte // 最近一次回复（9 字节头 + 可选 12 字节压力）
	btn            buttons.State
	readDelayMs    uint32 // 包间最小间隔，失败时自适应增大
	controllerType byte   // 0x45 查询得到的类型字节
	lastReadCycle  uint32 // 上次读包结束时的 DWT 周期数
	enRumble       bool
	enPressures    bool
}

// NewPlayStation 配置手柄引脚并等待接收器稳定。
// 引脚顺序与硬件接线一致：clock、attention、command (MOSI)、data (MISO)。
// 三个输出先置空闲高电平，然后等 10 ms 让手柄接收器上电稳定。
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

	// DWT 未启用时 DelayUs 立即返回，这里的稳定等待会失效。
	dwt.DelayUs(10000) // 10 ms 接收器稳定时间
	return p
}

// gamepadShiftinout 交换一个字节：LSB first。
// 每位顺序：在 CLK 高电平期间建立 CMD 位 → CLK 拉低并等 20 µs → 采样 DAT →
// CLK 拉高并等 20 µs。采样发生在时钟低电平相中，返回值同样按 LSB first 组装。
// 字节结束把 CMD 拉回空闲高，并留出 16 µs 字节间隔。
func (p *PlayStation) gamepadShiftinout(command byte) byte {
	var res byte
	for i := uint8(0); i < 8; i++ {
		if command&(1<<i) != 0 {
			p.cmd.High()
		} else {
			p.cmd.Low()
		}
		p.clk.Low()
		dwt.DelayUs(ctrlClk)

		// 时钟低电平期间数据已稳定，读取该位。
		if p.dat.Get() {
			res |= 1 << i
		}
		p.clk.High()
		dwt.DelayUs(ctrlClkHigh)
	}
	p.cmd.High()
	dwt.DelayUs(ctrlByteDelay)
	return res
}

// sendCommand 发送一个完整命令包，并等待配置的包间隔。
// ATT 拉低后先等 16 µs 再发首字节；整包发完拉高 ATT，再等 readDelayMs ms。
func (p *PlayStation) sendCommand(cmd []byte) {
	p.att.Low()
	dwt.DelayUs(ctrlByteDelay)

	for _, b := range cmd {
		p.gamepadShiftinout(b)
	}

	p.att.High()
	dwt.DelayUs(p.readDelayMs * 1000)
}

// readPacket 发送并读取一个 0x42 包，同时应用可选的震动电机参数。
// 只尝试一次；有效包更新按钮与 lastReadCycle，坏包保留旧按键状态。
func (p *PlayStation) readPacket(motor1 bool, motor2 byte) bool {
	now := dwt.Get()
	elapsedUs := dwt.CyclesToMicros(now - p.lastReadCycle)

	// 强制包间最小间隔；丢包时 readDelayMs 会自增，配置路径会把它复位。
	if elapsedUs < p.readDelayMs*1000 {
		dwt.DelayUs(p.readDelayMs*1000 - elapsedUs)
	}

	// 与 PS2X 一致：读包命令放栈上，前两字节固定，后面是电机/填充。
	var dword [9]byte
	dword[0] = 0x01
	dword[1] = commandRead
	if motor1 {
		dword[3] = 0xFF
	}
	if motor2 != 0 {
		dword[4] = byte(0x40 + (uint32(motor2)*0xBF)/255)
	}

	p.cmd.High()
	p.clk.High()
	p.att.Low()
	dwt.DelayUs(ctrlByteDelay)

	for i := 0; i < 9; i++ {
		p.ps2data[i] = p.gamepadShiftinout(dword[i])
	}

	// 压力模式的回复在 9 字节头之后还有 12 字节。
	if p.ps2data[1] == ModePressure {
		for i := 0; i < 12; i++ {
			p.ps2data[i+9] = p.gamepadShiftinout(pressureDummy[i])
		}
	}

	p.att.High()
	p.lastReadCycle = dwt.Get()

	// 只校验模式字节的高半字节 0x70（0x73 模拟 / 0x79 压力）；首字节等其他
	// 字段不校验。坏包不更新按键，并把间隔逐步加大到 10 ms。
	if p.ps2data[1]&0xF0 != 0x70 {
		if p.readDelayMs < 10 {
			p.readDelayMs++
		}
		return false
	}

	// 回复第 3、4 字节组成 16 位按键字，线上低有效。
	p.btn.Apply(uint16(p.ps2data[4])<<8 | uint16(p.ps2data[3]))
	return true
}

// ReadGamepadFast 读取一个 0x42 包并报告是否有效。
//
// 只尝试一次：不重试、不调用 Reconfigure。读包失败时保留上一次按键状态，
// 避免噪声包凭空制造按键；需要恢复掉线手柄时，应由慢路径（例如上锁时）调用
// Reconfigure。首个有效包到达之前，Button/ButtonPressed 都不会报告按下。
func (p *PlayStation) ReadGamepadFast() bool {
	return p.readPacket(false, 0)
}

// ReadGamepad 读取手柄，坏包最多重试 5 次；每次失败后发送一套
// enter/setMode/exit 配置并加大包间隔。它比 ReadGamepadFast 慢，适合
// 启动自检或示例程序，不应放进 10ms/50ms 控制热路径。
func (p *PlayStation) ReadGamepad(motor1 bool, motor2 byte) bool {
	for retry := 0; retry < 5; retry++ {
		if p.readPacket(motor1, motor2) {
			return true
		}
		p.reconfigureGamepad()
		dwt.DelayUs(p.readDelayMs * 1000)
	}
	return false
}

// reconfigureGamepad 发送不含类型查询的配置序列，用于坏包后的快速恢复。
func (p *PlayStation) reconfigureGamepad() {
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

// ConfigGamepad 执行初始握手并把手柄切到模拟模式。
// 返回 0 成功、1 无手柄应答、2 配置失败。pressures/rumble 选择是否额外发送
// 压力上报与震动映射配置包。
func (p *PlayStation) ConfigGamepad(pressures, rumble bool) int {
	p.enPressures = pressures
	p.enRumble = rumble
	return p.configure()
}

// Reconfigure 用最近一次 ConfigGamepad 选择的模式重跑握手与配置。
// 只供慢路径调用，快读路径永远不会调用它；返回码与 ConfigGamepad 相同。
func (p *PlayStation) Reconfigure() int {
	return p.configure()
}

// configure 是完整的配置流程：先探测两次，再最多重试 11 轮配置。
func (p *PlayStation) configure() int {
	p.cmd.High()
	p.clk.High()

	// 先读两包探测手柄是否存在、当前处于什么模式。用带重试的 ReadGamepad
	// 与实机验证过的 PS2X 配置路径一致；无手柄时这里会较快返回 1。
	p.ReadGamepad(false, 0)
	p.ReadGamepad(false, 0)

	// 0x42 不是正式模式值，但探测阶段可能读到，予以容忍。
	if p.ps2data[1] != ModeDigital && p.ps2data[1] != 0x42 &&
		p.ps2data[1] != ModeAnalog && p.ps2data[1] != ModePressure {
		return 1 // 无应答
	}

	var temp [9]byte
	p.readDelayMs = 1
	// 最多 11 轮：进入配置、查类型、设模式、可选震动/压力、退出配置，再读包
	// 验证。每失败一轮就把包间隔加 1 ms 后重试。
	for y := 0; y <= 10; y++ {
		p.sendCommand(enterConfig)
		dwt.DelayUs(ctrlByteDelay)
		p.cmd.High()
		p.clk.High()
		p.att.Low()
		dwt.DelayUs(ctrlByteDelay)
		for i := 0; i < 9; i++ {
			temp[i] = p.gamepadShiftinout(typeRead[i])
		}
		p.att.High()

		p.controllerType = temp[3]
		p.sendCommand(setMode)
		if p.enRumble {
			p.sendCommand(enableRumble)
		}
		if p.enPressures {
			p.sendCommand(setBytesLarge)
		}
		p.sendCommand(exitConfig)

		if p.ReadGamepad(false, 0) {
			return 0 // 配置成功，手柄已进入模拟/压力模式
		}
		if y == 10 {
			return 2 // 重试耗尽
		}
		p.readDelayMs++
	}
	return 2
}

// Button 报告给定按键当前是否被按下。线上格式低有效，取反在 buttons.State
// 内完成。首个有效包到达前恒为 false，因此接收器缺失时不会把零初始化状态
// 误报成"全部按下"。
func (p *PlayStation) Button(button uint16) bool {
	return p.btn.Down(button)
}

// ButtonPressed 报告自上一个有效包以来按键是否发生"按下"边沿。
// 首个有效包只建立边沿检测基线，故此前及该包本身都不会报告按下。
func (p *PlayStation) ButtonPressed(button uint16) bool {
	return p.btn.Pressed(button)
}

// GetStick 返回归一化到 ±90 的摇杆轴。
//
// 原始轴是 0..255，中心 128。中间死区为开区间 (118,138)，落在其中读作 0；
// 其余按线性映射：
//
//	stick = (raw - 128) * 90 / 128
//
// 整数除法向零截断，所以实际范围是 -90..+89，而不是严格的 ±90。若最近一包
// 不是模拟/压力模式，返回 0。Y 轴取反由应用层负责，使"前"为正。
func (p *PlayStation) GetStick(button byte) int16 {
	// 只有模拟和压力模式携带摇杆数据。
	if p.ps2data[1]&0xF0 != 0x70 {
		return 0
	}

	val := p.ps2data[button]
	// 死区端点 118/138 本身不滤除，分别映射到 -7/+7。
	if val > 118 && val < 138 {
		return 0
	}
	return int16((int(val) - 128) * 90 / 128)
}

// GetControllerType 返回最近一次配置握手检测到的手柄类型名称。
// 映射与 DS2_* 原始编码一致：0x03 DualShock2、0x01 DualShock、0x02
// GuitarHero、0x0C 旧固件的 DualShock，其余 Unknown。仅用于日志显示，
// 不改变协议流程。
func (p *PlayStation) GetControllerType() string {
	switch p.controllerType {
	case DS2_DualShock2:
		return "DualShock2"
	case DS2_DualShock:
		return "DualShock"
	case DS2_GuitarHero:
		return "GuitarHero"
	case DS2_DualShockLegacy:
		return "DualShock (legacy 0x0C)"
	default:
		return "Unknown"
	}
}
