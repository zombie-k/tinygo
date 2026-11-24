// Package oled 通过 I²C 驱动 128x64 的 SSD1306 OLED，并提供整帧 DMA 刷屏。
//
// 硬件接口：调用方先配好 I²C（车上 PB6/PB7、400 kHz），7 位地址通常 0x3C。
// 像素格式：GDDRAM 8 页 × 128 列，字节下标 page*128+x，位 y&7（bit0 在上）。
// 显示模式：初始化时选择水平寻址（0x20 0x00）并设置列 0..127、页 0..7；
// 之后一整帧只需发送 [0x40, 1024 字节]，控制器自动从页 0 走到页 7。
//
// 刷屏数据流：
//
//	Draw（只改 fb.Buffer，不碰总线）
//	    │
//	    ├─ Flush：若上一帧 DMA 未完成 → 返回 false（本帧丢弃，下次重试）
//	    │
//	    ├─ 把 1024 字节显存拷进 stage，stage[0]=0x40
//	    │
//	    ├─ DMA 可用：startDMA() 立即返回，CPU 继续控制循环
//	    │      DMA1_Channel6 从 stage 搬 1024 字节到 I2C1_DR
//	    │      Busy()/pollDMA() 在 DMA 完成后发 STOP
//	    │
//	    └─ DMA 不可用/启动失败：machine.I2C 阻塞发送整帧（约 23ms @400kHz）
//
// 为什么单个 stage 就够：DMA 在途时 Flush 直接丢帧，绝不会在 DMA 读完之前
// 覆盖 stage；fb.Buffer 是独立的绘图缓冲。这样比双缓冲省 1025 字节 RAM。
// 总线共享：OLED 与 PCA9685/MPU6050 共用 I2C1。DMA 进行中（Busy()==true）
// 时，应用层必须跳过其它 I2C 事务；本包的 FlushPage 也会直接返回 false。
// 显存/边界：page*128+x、bit=y&7；页号越界按失败/空操作处理。
package oled

import (
	"time"

	"github.com/zombie-k/tinygo/firmware/drivers/oled/fb"
)

const (
	CONTROL_COMMAND = 0x00 // Co=0, D/C#=0：后续字节全部是命令
	CONTROL_DATA    = 0x40 // Co=0, D/C#=1：后续字节全部是 GDDRAM 数据

	// PAGE_COMMAND_LEN 是一页刷新的命令窗口：0x00（命令）、0x21（列范围）、
	// 0x00/0x7F（列 0..127）、0x22（页范围）、page/page（只刷本页）。
	PAGE_COMMAND_LEN = 7
	// PAGE_DATA_LEN 是数据窗口：0x40（数据控制字节）加一整页 128 字节。
	PAGE_DATA_LEN = 1 + fb.WIDTH
	// FRAME_LEN 是整帧 DMA/阻塞缓冲：1 个控制字节 + 1024 字节显存。
	FRAME_LEN = 1 + fb.BUF_LEN
)

// I2C 是面板所需的最小 I²C 接口。把接口收窄成 Tx 后，驱动可以在主机上用
// fake 总线做单元测试；machine.I2C（含 *machine.I2C）天然满足该接口。
type I2C interface {
	Tx(addr uint16, w, r []byte) error
}

// initCommands 是 128x64 SSD1306 的上电初始化序列：
// 关显示、水平寻址模式、列 0..127、页 0..7、时钟分频、复用率 64、显示偏移 0、
// 起始行 0、开内部电荷泵、段重映射与 COM 扫描方向（匹配 PCB 安装方向）、
// COM 引脚配置、对比度、预充电、VCOMH、显示内容跟随 GDDRAM、正常极性、开显示。
// 水平寻址是整帧刷新的前提：写满 128 字节后列回 0、页自动 +1。
var initCommands = [...]byte{
	0xAE,       // 关显示
	0x20, 0x00, // 水平寻址模式
	0x21, 0x00, 0x7F, // 列地址范围 0..127
	0x22, 0x00, 0x07, // 页地址范围 0..7
	0xD5, 0x80, // 时钟分频 / 振荡频率
	0xA8, 0x3F, // multiplex ratio = 64 行
	0xD3, 0x00, // 显示垂直偏移 = 0
	0x40,       // 起始行 = 0
	0x8D, 0x14, // 使能内部电荷泵（模块无外部 VCC 时必须）
	0xA1,       // 段重映射：列 127 映射到 SEG0
	0xC8,       // COM 反向扫描，与 PCB 安装方向配套
	0xDA, 0x12, // COM 引脚：替代配置，适用于 128x64
	0x81, 0xCF, // 对比度
	0xD9, 0xF1, // 预充电周期
	0xDB, 0x40, // VCOMH 去选电平
	0xA4, // 显示内容跟随 GDDRAM
	0xA6, // 正常极性（非反白）
	0xAF, // 开显示
}

// Device 是一块挂在 I²C 总线上的 SSD1306 面板，带双缓冲整帧刷新。
// I²C 总线必须由调用方预先配置（车上是 PB6/PB7、400 kHz）。
type Device struct {
	i2c  I2C
	addr uint8
	buf  fb.Buffer

	// stage 是 DMA/阻塞发送缓冲。DMA 未完成时 Flush 丢帧，因此单缓冲安全。
	stage [FRAME_LEN]byte

	useDMA    bool  // 调用方是否允许 DMA（SetDMA）
	dmaOK     bool  // 硬件 DMA 是否初始化成功
	busy      bool  // 当前有 DMA 在途
	busyStart int64 // 本帧 DMA 启动时刻（UnixNano），用于时间超时
	dma       *dmaState
}

// DMA_TIMEOUT_NANOS 是一次整帧 DMA 的墙钟上限。1025B@400kHz 约 23ms；
// 100ms 足够覆盖启动/总线抖动。超过即 abort 并回退阻塞 I2C，避免
// 依赖 Busy() 被调用的频率（Wait() 紧循环时计数器方案会误杀正常传输）。
const DMA_TIMEOUT_NANOS int64 = 100_000_000

// New 包装 I²C 总线和 7 位地址（通常 0x3C）。它只建对象并准备控制字节，
// 不做 I/O；上电初始化要调用 Init。
func New(i2c I2C, addr uint8) *Device {
	d := &Device{i2c: i2c, addr: addr, useDMA: true}
	d.stage[0] = CONTROL_DATA
	return d
}

// Buffer 返回绘图显存，可配合 fb.ShowLine、fb.ShowLineBytes、fb.SetPixel 使用。
// 绘图只改内存，不触碰总线。
func (d *Device) Buffer() *fb.Buffer {
	return &d.buf
}

// Init 发送初始化序列、用零显存清屏，然后尝试初始化 DMA1_Channel6。
// 返回遇到的第一笔 I²C 错误；出错时面板可能只初始化了一部分。DMA 初始化
// 失败不视为错误：Flush 会自动回退阻塞 I²C。
func (d *Device) Init() error {
	// 初始化序列与 0x00 控制字节一起放进栈数组，一笔事务发完。
	var tx [1 + len(initCommands)]byte
	tx[0] = CONTROL_COMMAND
	copy(tx[1:], initCommands[:])
	if err := d.i2c.Tx(uint16(d.addr), tx[:], nil); err != nil {
		return err
	}

	// 整帧清屏：0x40 + 1024 字节零。初始化阶段阻塞发送可以接受。
	d.stage[0] = CONTROL_DATA
	for i := 1; i < FRAME_LEN; i++ {
		d.stage[i] = 0
	}
	if err := d.i2c.Tx(uint16(d.addr), d.stage[:], nil); err != nil {
		return err
	}
	d.buf.Clear()
	for page := 0; page < fb.PAGES; page++ {
		d.buf.ClearDirty(page)
	}

	// DMA 后端只支持 I2C1；失败时保持 dmaOK=false，走阻塞回退。
	d.dmaOK = d.initDMA()
	return nil
}

// Busy 报告是否有 DMA 在途；若已完成则在这里收尾（清 TC、发 STOP）并返回
// false。主机测试/无 DMA 构建中始终返回 false。应用层在访问共享 I2C 前应
// 先检查本方法。
func (d *Device) Busy() bool {
	if !d.busy {
		return false
	}
	if d.pollDMA() {
		d.busy = false
		d.busyStart = 0
		return false
	}
	if d.busyStart != 0 && time.Now().UnixNano()-d.busyStart > DMA_TIMEOUT_NANOS {
		d.abortDMA() // 超时：关通道、STOP、回退阻塞
		return false
	}
	return true
}

// DMAReady 报告当前是否启用 DMA 且硬件后端初始化成功。Init 之后可据此
// 在串口/UI 显示实际刷屏路径；DMA 启动超时后会自动置 false 并回退阻塞。
func (d *Device) DMAReady() bool { return d.useDMA && d.dmaOK }

// Flush 把当前显存作为一整帧发送。
//
//   - DMA 上一帧未完成：立即返回 false，本帧丢弃（由调用方稍后重试）；
//   - DMA 可用：拷贝到后台缓冲、交换前后台并启动 DMA，立即返回 true；
//   - DMA 不可用/启动失败：阻塞 I²C 发送整帧（约 23ms @400kHz），成功返回
//     true，失败返回 false。
//
// 成功（含 DMA 已启动）时会清空所有页的 dirty 标志，因为整帧已经覆盖全屏。
// 本方法不等待 DMA 完成，也不得在 DMA 进行中访问共享 I2C 总线。
func (d *Device) Flush() bool {
	if d.Busy() {
		return false // 上一帧还在路上，丢帧避免覆盖正在发送的 stage
	}

	d.stage[0] = CONTROL_DATA
	copy(d.stage[1:], d.buf.Bytes())

	// 每帧先用 0x00 控制字节重设列/页窗口，再发 0x40+1024B 数据。
	// 只依赖 Init 一次设置窗口不够稳：STOP 后 SSD1306 的地址指针状态
	// 取决于上一帧是否完整，重新设窗口可保证下一帧从 (0,0) 开始。
	var window = [7]byte{
		CONTROL_COMMAND,
		0x21, 0x00, 0x7F, // 列 0..127
		0x22, 0x00, 0x07, // 页 0..7
	}
	if err := d.i2c.Tx(uint16(d.addr), window[:], nil); err != nil {
		return false
	}

	if d.useDMA && d.dmaOK && d.startDMA() {
		d.clearDirty()
		return true
	}

	// 阻塞回退：DMA 未初始化、启动失败或调用方关闭 DMA。
	if err := d.i2c.Tx(uint16(d.addr), d.stage[:], nil); err != nil {
		return false
	}
	d.clearDirty()
	return true
}

// FlushPage 把显存的一页阻塞送到面板，分两笔事务：
//
//	命令窗口: 0x00, 0x21, 0, 127, 0x22, page, page
//	数据窗口: 0x40, 128 个数据字节
//
// 必须拆分：每笔 I²C 事务的第一个字节是控制字节，为整笔后续字节选定命令
// (0x00) 或数据 (0x40) 模式；混在一笔里会把像素字节当成命令执行。
// DMA 在途时直接返回 false（总线忙）；页号越界或 I²C 出错返回 false。
// dirty 标志只在两笔都成功后清除，失败页会在下次调用时重试。
//
// 整帧 Flush 是主路径；本方法保留给调试/回退和主机测试。
func (d *Device) FlushPage(page int) bool {
	if page < 0 || page >= fb.PAGES {
		return false
	}
	if d.Busy() {
		return false
	}
	if err := d.flushPage(page); err != nil {
		return false
	}
	d.buf.ClearDirty(page)
	return true
}

// flushPage 执行两笔阻塞总线事务，但不碰 dirty 标志（由调用方决定何时清除）。
func (d *Device) flushPage(page int) error {
	// 命令窗口：用列/页范围命令精确选中一页的 128 字节；水平寻址模式下
	// 写满一页后列自动回 0，但我们只发 128 字节，不会溢出到下一页。
	cmd := [PAGE_COMMAND_LEN]byte{
		CONTROL_COMMAND,
		0x21, 0x00, 0x7F, // 列 0..127
		0x22, byte(page), byte(page), // 页 page..page
	}
	if err := d.i2c.Tx(uint16(d.addr), cmd[:], nil); err != nil {
		return err
	}

	// 数据窗口：0x40 控制字节 + 本页 128 字节显存视图。
	var data [PAGE_DATA_LEN]byte
	data[0] = CONTROL_DATA
	copy(data[1:], d.buf.Page(page))
	return d.i2c.Tx(uint16(d.addr), data[:], nil)
}

// Wait 等待当前 DMA/阻塞传输完成，并收尾。只应在停车/初始化等非实时路径
// 调用；控制循环里不得调用（可能阻塞约 23ms）。
func (d *Device) Wait() {
	for d.Busy() {
	}
}

// SetDMA 开/关 DMA 刷新；关闭时先等待当前传输完成，避免半帧状态。
func (d *Device) SetDMA(enabled bool) {
	if !enabled {
		d.Wait()
	}
	d.useDMA = enabled
}

// clearDirty 在整帧发送成功后清空所有页的 dirty 标志。
func (d *Device) clearDirty() {
	for page := 0; page < fb.PAGES; page++ {
		d.buf.ClearDirty(page)
	}
}
