package display

import (
	"github.com/zombie-k/tinygo/pkg/dwt"
	"machine"
	"time"
)

// PCF8574 + LCD1602 引脚映射定义
// --- PCF8574 芯片引脚映射定义 ---
// I2C 转接板上的芯片 (PCF8574) 的 P0-P7 引脚是这样连接到 LCD1602 的：
// P0 -> RS (寄存器选择: 0=指令, 1=数据)
// P1 -> RW (读写选择: 0=写, 1=读。我们通常只写，所以常为0)
// P2 -> EN (使能信号: 下降沿触发读取)
// P3 -> Backlight (背光控制: 1=亮, 0=灭)
// P4 -> D4 (数据线 bit 4)
// P5 -> D5 (数据线 bit 5)
// P6 -> D6 (数据线 bit 6)
// P7 -> D7 (数据线 bit 7)
const (
	LCD_RS        = 0x01
	LCD_RW        = 0x02
	LCD_EN        = 0x04
	LCD_BACKLIGHT = 0x08
)

// --- HD44780 LCD 控制器指令集 ---
const (
	LCD_CLEAR_DISPLAY   = 0x01 // 清屏指令
	LCD_RETURN_HOME     = 0x02 // 光标归位指令
	LCD_ENTRY_MODE_SET  = 0x04 // 输入模式设置 (光标怎么移动)
	LCD_DISPLAY_CONTROL = 0x08 // 显示开关控制 (屏幕/光标/闪烁)
	LCD_FUNCTION_SET    = 0x20 // 功能设置 (数据位宽/行数/字体)
	LCD_SET_DD_RAM_ADDR = 0x80 // 设置光标位置 (DDRAM 地址)
)

// --- 显示控制标志位 ---
// 用于组合 LCD_DISPLAY_CONTROL 指令
const (
	LCD_DISPLAY_ON = 0x04 // 开显示
	LCD_CURSOR_OFF = 0x00 // 关光标
	LCD_BLINK_OFF  = 0x00 // 关光标闪烁
)

// --- 输入模式标志位 ---
// 用于组合 LCD_ENTRY_MODE_SET 指令
const (
	LCD_ENTRY_LEFT = 0x02 // 文字从左向右写
)

// --- 功能设置标志位 ---
// 用于组合 LCD_FUNCTION_SET 指令
const (
	LCD4_BIT_MODE = 0x00 // 4位数据模式 (因为 I2C转接板只有4根数据线 D4-D7)
	LCD2_LINE     = 0x08 // 双行显示
	LCD5X8_DOTS   = 0x00 // 5x8点阵字体
)

// LcdDisplay 结构体，保存屏幕的连接信息和状态
type Lcd struct {
	i2c       *machine.I2C
	address   uint16 // 设备地址 (0x27 或 0x3F)
	backlight uint8  // 当前背光状态
}

func NewLCD(i2c *machine.I2C, address uint8) (*Lcd, error) {
	lcd := &Lcd{
		i2c:       i2c,
		address:   uint16(address),
		backlight: LCD_BACKLIGHT,
	}

	time.Sleep(time.Millisecond * 50)

	// 2. 初始化序列 (参考 HD44780 数据手册 Figure 24)
	// 因为 LCD 上电默认可能是 8位模式，我们需要把它“骗”进 4位模式。
	// 这个过程非常严格，必须按顺序发送几次 0x03。
	// 发送 0x03 (三次复位操作)
	lcd.write4Bits(0x03 << 4)
	dwt.DelayUs(5000)
	lcd.write4Bits(0x03 << 4)
	dwt.DelayUs(200)
	lcd.write4Bits(0x03 << 4)
	dwt.DelayUs(200)

	// 3. 切换到 4位模式
	lcd.write4Bits(0x02 << 4)
	dwt.DelayUs(200)

	// 4. 发送具体的配置指令
	// 设置功能: 4位模式, 2行显示, 5x8字体
	lcd.command(LCD_FUNCTION_SET | LCD4_BIT_MODE | LCD2_LINE | LCD5X8_DOTS)
	// 设置显示: 开屏幕, 关光标, 关闪烁
	lcd.command(LCD_DISPLAY_CONTROL | LCD_DISPLAY_ON | LCD_CURSOR_OFF | LCD_BLINK_OFF)
	// 清屏
	lcd.command(LCD_CLEAR_DISPLAY)
	dwt.DelayUs(2000)
	// 设置输入模式: 文字左对齐
	lcd.command(LCD_ENTRY_MODE_SET | LCD_ENTRY_LEFT)

	return lcd, nil
}

// --- 底层通信函数 ---

// send 发送一个字节的数据到 LCD
// value: 要发送的 8位 数据
// mode: LCD_RS (1) 表示发数据，0 表示发指令
// 原理: 因为我们在 4位模式，所以要把 1个字节拆成 2次 发送 (高4位先发，低4位后发)
func (l *Lcd) send(value uint8, mode uint8) {
	highnib := value & 0xF0       // 取高4位 (e.g. 0xAB -> 0xA0)
	lownib := (value << 4) & 0xF0 // 取低4位并移到高位 (e.g. 0xAB -> 0xB0)

	// 分两次写入 I2C，每次都要带上 mode (RS位)
	l.write4Bits(highnib | mode)
	l.write4Bits(lownib | mode)
}

// write4Bits 将 4位数据 + 控制位 写入 PCF8574
// 这一步会触发 EN 引脚的脉冲，让 LCD 读取数据
func (l *Lcd) write4Bits(value uint8) {
	l.expanderWrite(value)
	l.pulseEnable(value)
}

// expanderWrite 最底层的 I2C 发送
// 它可以把数据直接写到 PCF8574 的 P0-P7 引脚上
// 注意：每次发送必须“或”上 backlight，否则背光会灭掉！
func (l *Lcd) expanderWrite(data uint8) {
	l.i2c.Tx(l.address, []byte{data | l.backlight}, nil)
}

// pulseEnable 产生 EN 引脚的脉冲信号
// LCD 的时序要求：数据准备好 -> EN拉高 -> 稍等 -> EN拉低 (在下降沿读取数据)
func (l *Lcd) pulseEnable(data uint8) {
	l.expanderWrite(data | LCD_EN) // EN High
	dwt.DelayNs(500)
	l.expanderWrite(data & ^uint8(LCD_EN)) // EN Low
	dwt.DelayUs(40)
}

// --- 高层接口函数 ---

// command 发送指令 (如清屏、移动光标)
// RS = 0
func (l *Lcd) command(value uint8) {
	l.send(value, 0)
}

// write 发送字符数据 (如 'A', 'B')
// RS = 1
func (l *Lcd) write(value uint8) {
	l.send(value, LCD_RS)
}

// Print 简单的两行文字显示封装
func (l *Lcd) Print(line1, line2 string) {
	l.command(LCD_CLEAR_DISPLAY)
	dwt.DelayUs(2000)

	l.command(LCD_SET_DD_RAM_ADDR | 0x00) // 光标移到第一行开头
	for i := 0; i < len(line1); i++ {
		l.write(line1[i])
	}
	l.command(LCD_SET_DD_RAM_ADDR | 0x40)
	for i := 0; i < len(line2); i++ {
		l.write(line2[i])
	}
}

// ShowStatus 专用于小车的状态显示 (不频繁清屏，防止闪烁)
func (l *Lcd) ShowStatus(mode string, dist int32) {
	l.command(LCD_SET_DD_RAM_ADDR | 0x40)

	distStr := "Dist: ----    "
	if dist > 0 {
		distStr = "Dist: " + itoa(int(dist)) + "mm    "
	}
	// 截断防止溢出屏幕 (16个字符)
	if len(distStr) > 16 {
		distStr = distStr[:16]
	}
	for i := 0; i < len(distStr); i++ {
		l.write(distStr[i])
	}
}

// itoa 整数转字符串辅助函数
func itoa(val int) string {
	if val == 0 {
		return "0"
	}
	s := ""
	for val > 0 {
		digit := val % 10
		s = string('0'+byte(digit)) + s
		val = val / 10
	}
	return s
}

// padString 用空格补齐字符串，用于覆盖旧内容，防止残影
func padString(s string, length int) string {
	for len(s) < length {
		s += " "
	}
	return s[:length]
}
