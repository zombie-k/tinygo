package oled

import (
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"machine"
	"runtime/volatile"
)

// ---------------------------------------------------------------------------
// 显存尺寸：128 列 × 8 个 Page（每 Page 8 像素高）= 1024 字节。
// 详见 PROTOCOL.md「显存怎么排布」。
// ---------------------------------------------------------------------------
const (
	WIDTH   = 128
	HEIGHT  = 64
	PAGES   = HEIGHT / 8 // 8
	BUF_LEN = WIDTH * PAGES
)

// frame 是「可直接给 DMA 当源」的一整帧。
//
// 内存布局必须连续：
//
//	[0]    = 0x40   ← I2C 控制字节：D/C#=1，后面全是 GDDRAM 数据
//	[1..]  = 1024B  ← 像素（不是命令！）
//
// DMA 从 &ctrl 开始传 1025 字节，OLED 先看到 0x40，再吃满一屏像素。
type frame struct {
	ctrl byte          // 必须保持 0x40
	pix  [BUF_LEN]byte // page*128+x 索引，见 SetPixel
}

// Device 一台挂在 I2C 上的 SSD1306。
// addr 存的是 7 位地址（如 0x3C），machine.I2C.Tx 会自己左移；
// 手写寄存器发地址时要用 addr<<1（见 flush 里 i2cStartWrite）。
type Device struct {
	i2c  *machine.I2C
	addr uint16

	frames  [2]frame // 双缓冲：画一块、DMA 另一块
	drawIdx uint8    // 当前 CPU 绘制用哪一块
	busy    volatile.Register8

	width, height int16
}

// New 只建对象，不碰总线。
// i2c 须已 Configure（小车常用 400kHz，PB6/PB7）。
// 向 i2cbus 注册 AbortDMA：舵机/MPU 的 RunControl 可打断刷屏。
func New(i2c *machine.I2C, addr uint8) *Device {
	d := &Device{
		i2c:    i2c,
		addr:   uint16(addr),
		width:  WIDTH,
		height: HEIGHT,
	}
	// 两帧头都写上数据控制字节，之后再也别改成 0x00
	d.frames[0].ctrl = 0x40
	d.frames[1].ctrl = 0x40
	i2cbus.SetDisplayPreempt(AbortDMA)
	return d
}

// Init 上电序列：每条都是「命令」，所以走 writeCmd → 前面自动加 0x00。
//
// 下面每个数字的含义见 PROTOCOL.md 表格；这里再标一遍方便对着逻辑分析仪看：
//
//	0xAE           关显示（改配置时先关）
//	0xD5, 0x80     时钟
//	0xA8, 0x3F     复用 64 行
//	0xD3, 0x00     偏移 0
//	0x40           ★这是命令「起始行=0」，不是 I2C 控制字节
//	0x8D, 0x14     电荷泵开（模块板常见）
//	0x20, 0x00     水平寻址（整屏顺序写 1024 字节才对得上）
//	0xA1 / 0xC8    左右/上下方向（装反了就改这两个）
//	0xDA, 0x12     COM 配置
//	0x81, 0xCF     对比度
//	0xD9, 0xF1     预充电
//	0xDB, 0x40     VCOMH（又是命令码 0x40，仍跟在控制字节 0x00 后）
//	0xA4 / 0xA6    显示 RAM / 正常极性
//	0xAF           开显示
func (d *Device) Init() {
	d.writeCmd(
		0xAE,
		0xD5, 0x80,
		0xA8, 0x3F,
		0xD3, 0x00,
		0x40,
		0x8D, 0x14,
		0x20, 0x00,
		0xA1,
		0xC8,
		0xDA, 0x12,
		0x81, 0xCF,
		0xD9, 0xF1,
		0xDB, 0x40,
		0xA4,
		0xA6,
		0xAF,
	)
	d.Clear()
	d.Flush() // 首帧阻塞刷黑屏，确认链路
}

// Busy：DMA（或 stub 阻塞发送）是否还在占用总线。
func (d *Device) Busy() bool {
	return d.busy.Get() != 0
}

// WaitIdle 忙等 busy 清零（带上限，防止 Abort 异常时死循环）。
// 超时仍 busy 时 AbortDMA：电机 EMI/掉电常让 I2C DMA 卡死；若不掐断，
// busy+i2cbus 锁一直占着，后续每次 Flush/WaitIdle 空转到上限，主环像挂死。
func (d *Device) WaitIdle() {
	for i := 0; i < 2_000_000 && d.Busy(); i++ {
	}
	if d.Busy() {
		AbortDMA()
	}
}

// Clear 只清「正在画」的那一帧像素，不发 I2C。
func (d *Device) Clear() {
	pix := d.frames[d.drawIdx].pix[:]
	for i := range pix {
		pix[i] = 0
	}
}

// SetPixel 写入绘制缓冲（尚未上屏，要 Flush/FlushAsync 才看见）。
//
//	page = y/8，bit = y%8，index = page*128 + x
func (d *Device) SetPixel(x, y int16, on bool) {
	if x < 0 || x >= d.width || y < 0 || y >= d.height {
		return
	}
	page := y >> 3
	bit := uint8(y & 7)
	i := int(page)*WIDTH + int(x)
	if on {
		d.frames[d.drawIdx].pix[i] |= 1 << bit
	} else {
		d.frames[d.drawIdx].pix[i] &^= 1 << bit
	}
}

// ShowLine 把一行调试字画进缓冲。row=0..7 对应 8 个 Page 的顶边。
func (d *Device) ShowLine(row int, text string) {
	d.ShowLineBytes(row, []byte(text))
}

// ShowLineBytes 与 ShowLine 相同，但接受 []byte，便于主循环零分配拼行。
func (d *Device) ShowLineBytes(row int, text []byte) {
	if row < 0 || row > 7 {
		return
	}
	d.drawBytes(0, int16(row*8), text)
}

func (d *Device) drawBytes(x, y int16, s []byte) {
	cx := x
	for i := 0; i < len(s); i++ {
		d.drawChar(cx, y, s[i])
		cx += 6 // 5 像素字宽 + 1 列空隙
		if cx > WIDTH-6 {
			break
		}
	}
}

func (d *Device) drawChar(x, y int16, ch byte) {
	if ch < 32 || ch > 126 {
		ch = '?'
	}
	g := font5x7[ch-32]
	for col := int16(0); col < 5; col++ {
		line := g[col]
		for row := int16(0); row < 7; row++ {
			on := (line>>uint8(row))&1 != 0
			d.SetPixel(x+col, y+row, on)
		}
	}
}

// writeCmdLocked：已持 i2cbus 锁。使用固定栈缓冲零堆分配，返回 Tx 是否成功。
//
// 发出的字节流（以地址 0x3C 为例）：
//
//	START | 0x78(写地址) | 0x00(命令控制字节) | cmd... | STOP
//
// tmp[0]=0x00 是「后面是命令」；tmp[1:]=具体命令码。
func (d *Device) writeCmdLocked(cmd ...byte) bool {
	var tmp [32]byte
	if 1+len(cmd) > len(tmp) {
		return false
	}
	tmp[0] = 0x00 // Co=0, D/C#=0 → Command
	copy(tmp[1:], cmd)
	return d.i2c.Tx(d.addr, tmp[:1+len(cmd)], nil) == nil
}

// writeCmd：初始化用；等总线，不抢占控制类事务。
func (d *Device) writeCmd(cmd ...byte) {
	d.WaitIdle()
	if !i2cbus.Lock() {
		return
	}
	d.writeCmdLocked(cmd...)
	i2cbus.Unlock()
}

// Flush：阻塞直到整帧进芯片（Init 用）。
func (d *Device) Flush() {
	d.WaitIdle()
	if !d.beginFlush(true) {
		return
	}
	d.WaitIdle()
}

// FlushAsync：显示最低优先级。
//   - 上帧 DMA 未完 → false
//   - 总线被舵机/MPU 占用（TryLock 失败）→ false（本帧不刷）
//   - 成功启动后立刻返回；之后可被 AbortDMA 打断
func (d *Device) FlushAsync() bool {
	if d.Busy() {
		return false
	}
	return d.beginFlush(false)
}

// beginFlush：
//  1. 抢/试总线锁
//  2. 交换双缓冲下标
//  3. 用 0x00 控制字节发「全屏窗口」命令（短）
//  4. startDMA：用 0x40 开头 DMA 1024 像素（长，锁保持到结束或 Abort）
//
// 窗口命令含义：
//
//	0x21, colStart, colEnd  → 列 0..127
//	0x22, pageStart, pageEnd → Page 0..7
func (d *Device) beginFlush(block bool) bool {
	if block {
		if !i2cbus.Lock() {
			return false
		}
	} else if !i2cbus.TryLock() {
		return false
	}

	flushIdx := d.drawIdx

	// ★ 命令事务（控制字节 0x00），与下面 DMA 数据事务分开；失败则中止，不翻转双缓冲下标
	if !d.writeCmdLocked(0x21, 0, 127, 0x22, 0, 7) {
		i2cbus.Unlock()
		return false
	}

	if !d.startDMA(flushIdx) {
		i2cbus.Unlock()
		return false
	}
	d.drawIdx ^= 1 // 仅在 DMA 成功启动后交换，避免失败后下次重试刷出旧缓冲
	return true
}
