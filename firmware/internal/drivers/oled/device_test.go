package oled

import (
	"bytes"
	"errors"
	"testing"
	"unsafe"
)

// fakeI2C 记录每一笔事务，并可让指定下标的调用失败。failAt 是零基调用序号，
// -1 表示永不失败。
type fakeI2C struct {
	calls  [][]byte
	addrs  []uint16
	failAt int
}

func newFakeI2C() *fakeI2C { return &fakeI2C{failAt: -1} }

// Tx 复制并保存写入数据与目标地址，再按 failAt 决定是否报错。
func (f *fakeI2C) Tx(addr uint16, w, r []byte) error {
	cp := make([]byte, len(w))
	copy(cp, w)
	f.calls = append(f.calls, cp)
	f.addrs = append(f.addrs, addr)
	if f.failAt == len(f.calls)-1 {
		return errors.New("fake i2c failure")
	}
	return nil
}

// TestFlushPageTwoTransactions 锁定 SSD1306 的线上格式：命令窗口和数据窗口
// 必须各成一笔事务、各带自己的控制字节。若合成一笔，0x40 会被当成"设置起始
// 行"命令，像素数据也会被当成命令执行。
func TestFlushPageTwoTransactions(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)

	d.Buffer().Clear()               // 全部页清零并标脏
	d.Buffer().SetPixel(0, 24, true) // y=24 -> page 3，x=0，bit 0
	if !d.FlushPage(3) {
		t.Fatal("FlushPage reported failure")
	}

	// 每页恰好两笔事务，且都发往 0x3C。
	if len(f.calls) != 2 {
		t.Fatalf("Tx calls = %d, want 2", len(f.calls))
	}
	for i, addr := range f.addrs {
		if addr != 0x3C {
			t.Fatalf("call %d addr = 0x%02X, want 0x3C", i, addr)
		}
	}

	// 水平寻址模式下用列/页范围精确选中第 3 页：列 0..127、页 3..3。
	wantCmd := []byte{0x00, 0x21, 0x00, 0x7F, 0x22, 0x03, 0x03}
	if !bytes.Equal(f.calls[0], wantCmd) {
		t.Fatalf("command window = % X, want % X", f.calls[0], wantCmd)
	}

	data := f.calls[1]
	if len(data) != 1+128 {
		t.Fatalf("data window len = %d, want 129", len(data))
	}
	if data[0] != 0x40 {
		t.Fatalf("data control byte = 0x%02X, want 0x40", data[0])
	}
	// 字节 0 的 bit0 对应 (0,24)，其余像素应为 0。
	if data[1] != 0x01 {
		t.Fatalf("data[1] = 0x%02X, want 0x01", data[1])
	}
	for i, v := range data[2:] {
		if v != 0 {
			t.Fatalf("data[%d] = 0x%02X, want 0", i+2, v)
		}
	}

	if d.Buffer().Dirty(3) {
		t.Fatal("successful flush must clear the dirty page")
	}
}

// TestFlushPageDataFailureRetries 验证数据窗口失败时页面保持 dirty，
// 之后成功刷新才清除。
func TestFlushPageDataFailureRetries(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	d.Buffer().Clear()

	f.failAt = 1 // 第二笔调用（数据窗口）失败
	if d.FlushPage(2) {
		t.Fatal("FlushPage must report a data-window failure")
	}
	if len(f.calls) != 2 {
		t.Fatalf("Tx calls = %d, want 2", len(f.calls))
	}
	if !d.Buffer().Dirty(2) {
		t.Fatal("failed flush must keep the page dirty")
	}

	f.failAt = -1
	if !d.FlushPage(2) {
		t.Fatal("retry failed")
	}
	if len(f.calls) != 4 {
		t.Fatalf("Tx calls after retry = %d, want 4", len(f.calls))
	}
	if d.Buffer().Dirty(2) {
		t.Fatal("successful retry must clear the dirty page")
	}
}

// TestFlushPageCommandFailure 验证命令窗口失败后不会再发数据窗口，
// 并保持该页 dirty。
func TestFlushPageCommandFailure(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	d.Buffer().Clear()

	f.failAt = 0
	if d.FlushPage(0) {
		t.Fatal("FlushPage must report a command-window failure")
	}
	if len(f.calls) != 1 {
		t.Fatalf("Tx calls = %d, want 1", len(f.calls))
	}
	if !d.Buffer().Dirty(0) {
		t.Fatal("failed flush must keep the page dirty")
	}
}

// TestFlushPageOutOfRange 验证非法页号在碰总线之前就被拒绝。
func TestFlushPageOutOfRange(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	if d.FlushPage(-1) || d.FlushPage(8) {
		t.Fatal("out-of-range page accepted")
	}
	if len(f.calls) != 0 {
		t.Fatalf("Tx calls = %d, want 0", len(f.calls))
	}
}

// TestInit 验证初始化与整帧清屏：1 笔配置事务（0x00 + initCommands），
// 1 笔 1025 字节数据事务（0x40 + 1024 字节零）。主机无 DMA，不会启动异步传输。
func TestInit(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	if err := d.Init(); err != nil {
		t.Fatalf("Init: %v", err)
	}

	if len(f.calls) != 2 {
		t.Fatalf("Tx calls = %d, want 2", len(f.calls))
	}
	init := f.calls[0]
	if init[0] != 0x00 {
		t.Fatalf("init control byte = 0x%02X", init[0])
	}
	if !bytes.Equal(init[1:], initCommands[:]) {
		t.Fatal("init command payload mismatch")
	}
	// 初始化必须切到水平寻址并设置 0..127/0..7 范围，否则整帧不会跨页。
	if !bytes.Contains(init, []byte{0x20, 0x00, 0x21, 0x00, 0x7F, 0x22, 0x00, 0x07}) {
		t.Fatal("init sequence lacks horizontal addressing/window setup")
	}

	data := f.calls[1]
	if len(data) != 1+1024 || data[0] != 0x40 {
		t.Fatalf("clear frame header = % X (len %d)", data[:min(2, len(data))], len(data))
	}
	for i, v := range data[1:] {
		if v != 0 {
			t.Fatalf("clear data[%d] = 0x%02X, want blank", i, v)
		}
	}
	for page := 0; page < 8; page++ {
		if d.Buffer().Dirty(page) {
			t.Fatalf("page %d still dirty after Init", page)
		}
	}
}

// TestFlushFullFrame 锁定整帧线上格式：Flush 先发 0x00 列/页窗口命令，
// 再阻塞发送 [0x40, 1024 字节显存]；像素位置与 page*128+x、bit=y&7 一致，
// 成功后所有页 dirty 清零。
func TestFlushFullFrame(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	d.Buffer().Clear()
	d.Buffer().SetPixel(127, 63, true) // 最后一页最后一列的最高位
	if !d.Flush() {
		t.Fatal("Flush reported failure")
	}
	if len(f.calls) != 2 {
		t.Fatalf("Tx calls = %d, want 2", len(f.calls))
	}
	wantWindow := []byte{0x00, 0x21, 0x00, 0x7F, 0x22, 0x00, 0x07}
	if !bytes.Equal(f.calls[0], wantWindow) {
		t.Fatalf("window = % X, want % X", f.calls[0], wantWindow)
	}
	data := f.calls[1]
	if len(data) != 1+1024 {
		t.Fatalf("frame len = %d, want 1025", len(data))
	}
	if data[0] != 0x40 {
		t.Fatalf("control byte = 0x%02X, want 0x40", data[0])
	}
	// (127,63)：页 7、页内位 7 → 下标 1+7*128+127 = 1024。
	if data[1024] != 0x80 {
		t.Fatalf("data[1024] = 0x%02X, want 0x80", data[1024])
	}
	for i := 1; i < 1024; i++ {
		if data[i] != 0 {
			t.Fatalf("data[%d] = 0x%02X, want 0", i, data[i])
		}
	}
	for page := 0; page < 8; page++ {
		if d.Buffer().Dirty(page) {
			t.Fatalf("page %d still dirty after Flush", page)
		}
	}
}

// TestFlushBlockingFailureRetries 验证整帧阻塞发送失败时 Flush 返回 false，
// 下一次调用仍能重新发送同一帧（显存未被破坏）。
func TestFlushBlockingFailureRetries(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	d.Buffer().Clear()
	f.failAt = 0 // 窗口命令失败，不应继续发数据帧
	if d.Flush() {
		t.Fatal("Flush must report the I2C error")
	}
	if len(f.calls) != 1 {
		t.Fatalf("Tx calls after window failure = %d, want 1", len(f.calls))
	}
	f.failAt = -1
	if !d.Flush() {
		t.Fatal("retry failed")
	}
	if len(f.calls) != 3 { // 失败的窗口 + 重试的窗口 + 数据帧
		t.Fatalf("Tx calls = %d, want 3", len(f.calls))
	}
}

// TestInitFailureStopsEarly 验证第一笔 I²C 错误就会终止 Init，不再继续清屏。
func TestInitFailureStopsEarly(t *testing.T) {
	f := newFakeI2C()
	f.failAt = 0
	d := New(f, 0x3C)
	if err := d.Init(); err == nil {
		t.Fatal("Init must return the I2C error")
	}
	if len(f.calls) != 1 {
		t.Fatalf("Tx calls = %d, want 1", len(f.calls))
	}
}

// TestDeviceSizeBudget 锁定 OLED 驱动的内存预算：Device 内含 1024 字节显存、
// 1025 字节整帧发送缓冲和少量状态，应 ≤ 2100 字节。TinyGo 把 newHardware
// 的对象放在堆上，-size short 的 bss 不计入这部分，因此用编译期结构大小
// 作为 RAM 预算的第二道检查。
func TestDeviceSizeBudget(t *testing.T) {
	const maxBytes = 2100
	if got := unsafe.Sizeof(Device{}); got > maxBytes {
		t.Fatalf("oled.Device = %d bytes, want <= %d", got, maxBytes)
	}
}
