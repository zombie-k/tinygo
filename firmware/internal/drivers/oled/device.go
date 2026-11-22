// Package oled 通过 I²C 按页驱动 128x64 的 SSD1306 OLED。
// 硬件接口：调用方先配好 I²C（车上 PB6/PB7、400 kHz），7 位地址通常 0x3C。
// 本驱动无 DMA、中断与总线仲裁，所有写操作都在调用方 goroutine 阻塞完成，
// 显示流量不会抢占或饿死控制路径。
// 时序：刷新一页是两次阻塞事务——4 字节命令窗口 + 129 字节数据窗口，共 133
// 字节，400 kHz 下约 3.3 ms；拆两笔是因为一笔事务只允许一个控制字节，命令与
// 像素数据不能混写。
// 显存/边界：page*128+x、bit=y&7；dirty 仅在两笔都成功后清除，失败页下次重试。
package oled

import (
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
)

const (
	controlCommand = 0x00 // Co=0, D/C#=0：后续字节全部是命令
	controlData    = 0x40 // Co=0, D/C#=1：后续字节全部是 GDDRAM 数据

	// pageCommandLen 是一页刷新的命令窗口：0x00（命令）、0xB0|page（设页）、
	// 0x00/0x10（列地址 0 的低/高半字节）。
	pageCommandLen = 4
	// pageDataLen 是数据窗口：0x40（数据控制字节）加一整页 128 字节。
	pageDataLen = 1 + fb.Width
)

// I2C 是面板所需的最小 I²C 接口。把接口收窄成 Tx 后，驱动可以在主机上用
// fake 总线做单元测试；machine.I2C（含 *machine.I2C）天然满足该接口。
type I2C interface {
	Tx(addr uint16, w, r []byte) error
}

// initCommands 是 128x64 SSD1306 的上电初始化序列，按顺序为：
// 关显示、时钟分频、复用率 64、显示偏移 0、起始行 0、开内部电荷泵、
// 页寻址模式（0x20 0x02，之后用 0xB0|page 选页）、段重映射与 COM 扫描方向
// （匹配 PCB 的安装方向）、COM 引脚配置、对比度、预充电、VCOMH、从显存显示、
// 正常极性、开显示。
var initCommands = [...]byte{
	0xAE,       // 关显示
	0xD5, 0x80, // 时钟分频 / 振荡频率
	0xA8, 0x3F, // multiplex ratio = 64 行
	0xD3, 0x00, // 显示垂直偏移 = 0
	0x40,       // 起始行 = 0
	0x8D, 0x14, // 使能内部电荷泵（模块无外部 VCC 时必须）
	0x20, 0x02, // 页寻址模式：0xB0|page 选择写入页
	0xA1,       // 段重映射：列 127 映射到 SEG0（水平镜像）
	0xC8,       // COM 反向扫描（垂直镜像），与 PCB 安装方向配套
	0xDA, 0x12, // COM 引脚：替代配置，适用于 128x64
	0x81, 0xCF, // 对比度
	0xD9, 0xF1, // 预充电周期
	0xDB, 0x40, // VCOMH 去选电平
	0xA4, // 显示内容跟随 GDDRAM
	0xA6, // 正常极性（非反白）
	0xAF, // 开显示
}

// Device 是一块挂在 I²C 总线上的 SSD1306 面板。
// I²C 总线必须由调用方预先配置（车上是 PB6/PB7、400 kHz）。
type Device struct {
	i2c  I2C
	addr uint8
	buf  fb.Buffer
}

// New 包装一个 I²C 总线和 7 位面板地址（通常是 0x3C）。它不做任何 I/O；
// 上电初始化要调用 Init。
func New(i2c I2C, addr uint8) *Device {
	return &Device{i2c: i2c, addr: addr}
}

// Buffer 返回调用方绘图用的显存，可配合 fb.ShowLine、fb.ShowLineBytes、
// fb.SetPixel 等使用。绘图只改内存，不触碰总线。
func (d *Device) Buffer() *fb.Buffer {
	return &d.buf
}

// Init 发送 SSD1306 初始化序列，并用全零显存刷新 8 页以清屏。
// 返回遇到的第一笔 I²C 错误；出错时面板可能只初始化了一部分，调用方自行
// 决定重试还是继续无显示运行。
func (d *Device) Init() error {
	// 初始化序列与 0x00 控制字节一起放进一个栈数组，一笔事务发完。
	var tx [1 + len(initCommands)]byte
	tx[0] = controlCommand
	copy(tx[1:], initCommands[:])
	if err := d.i2c.Tx(uint16(d.addr), tx[:], nil); err != nil {
		return err
	}

	d.buf.Clear()
	for page := 0; page < fb.Pages; page++ {
		if err := d.flushPage(page); err != nil {
			return err
		}
		d.buf.ClearDirty(page)
	}
	return nil
}

// FlushPage 把显存的一页送到面板，分两笔事务：
//
//	命令窗口: 0x00, 0xB0|page, 0x00, 0x10
//	数据窗口: 0x40, 128 个数据字节
//
// 必须拆分：每笔 I²C 事务的第一个字节是控制字节，为整笔后续字节选定命令
// (0x00, Co=0) 或数据 (0x40, Co=0) 模式，直到 STOP。混在一笔里会把像素
// 字节当成命令执行。
//
// 两个缓冲区都是栈数组，不产生堆分配。页号越界或 I²C 出错返回 false；
// dirty 标志只在两笔都成功后清除，失败页会在下次调用时重试。
func (d *Device) FlushPage(page int) bool {
	if page < 0 || page >= fb.Pages {
		return false
	}
	if err := d.flushPage(page); err != nil {
		return false
	}
	d.buf.ClearDirty(page)
	return true
}

// flushPage 执行两笔总线事务，但不碰 dirty 标志（由调用方决定何时清除）。
func (d *Device) flushPage(page int) error {
	// 命令窗口：选页 + 列地址归零。低半字节 0x00、高半字节 0x10 合起来是
	// 列 0；页寻址模式下写满 128 字节后列地址自动回到本页起点。
	cmd := [pageCommandLen]byte{
		controlCommand,
		0xB0 | byte(page), // 设置 GDDRAM 页起始
		0x00,              // 列地址低半字节 = 0
		0x10,              // 列地址高半字节 = 0
	}
	if err := d.i2c.Tx(uint16(d.addr), cmd[:], nil); err != nil {
		return err
	}

	// 数据窗口：0x40 控制字节 + 本页 128 字节显存视图。
	var data [pageDataLen]byte
	data[0] = controlData
	copy(data[1:], d.buf.Page(page))
	return d.i2c.Tx(uint16(d.addr), data[:], nil)
}
