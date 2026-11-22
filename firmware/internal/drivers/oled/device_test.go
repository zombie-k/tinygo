package oled

import (
	"bytes"
	"errors"
	"testing"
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

	wantCmd := []byte{0x00, 0xB3, 0x00, 0x10} // 0xB0 | page 3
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

// TestInit 验证初始化序列与清屏刷新：1 笔配置事务，加上每页 2 笔，共 17 笔。
func TestInit(t *testing.T) {
	f := newFakeI2C()
	d := New(f, 0x3C)
	if err := d.Init(); err != nil {
		t.Fatalf("Init: %v", err)
	}

	if want := 1 + 2*8; len(f.calls) != want {
		t.Fatalf("Tx calls = %d, want %d", len(f.calls), want)
	}
	// 第一笔必须以命令控制字节开头，后接完整 initCommands。
	init := f.calls[0]
	if init[0] != 0x00 {
		t.Fatalf("init control byte = 0x%02X", init[0])
	}
	if !bytes.Equal(init[1:], initCommands[:]) {
		t.Fatal("init command payload mismatch")
	}

	// 其余 16 笔按页交替：命令窗口 + 129 字节全零数据窗口，且 dirty 已清。
	for page := 0; page < 8; page++ {
		cmd := f.calls[1+2*page]
		wantCmd := []byte{0x00, 0xB0 | byte(page), 0x00, 0x10}
		if !bytes.Equal(cmd, wantCmd) {
			t.Fatalf("page %d command window = % X, want % X", page, cmd, wantCmd)
		}
		data := f.calls[2+2*page]
		if len(data) != 129 || data[0] != 0x40 {
			t.Fatalf("page %d data window header = % X", page, data[:min(2, len(data))])
		}
		for i, v := range data[1:] {
			if v != 0 {
				t.Fatalf("page %d data[%d] = 0x%02X, want blank", page, i, v)
			}
		}
		if d.Buffer().Dirty(page) {
			t.Fatalf("page %d still dirty after Init", page)
		}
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
