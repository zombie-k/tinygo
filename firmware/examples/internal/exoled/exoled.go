//go:build tinygo

// Package exoled 提供 firmware/examples 共用的 I2C1 + SSD1306 OLED 初始化与刷新辅助。
// 独立于 internal/demo，避免非 OLED 示例引入 driver/oled 的 DMA1_Channel6 中断注册。
package exoled

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/driver/oled"
)

// InitI2C 执行 9 时钟总线解锁、配置 I2C1 400kHz、等待 50ms 稳定后初始化 0x3C OLED。
func InitI2C(scl, sda machine.Pin) (*machine.I2C, *oled.Device) {
	oled.RecoverI2C(scl, sda)
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       scl,
		SDA:       sda,
	})
	time.Sleep(50 * time.Millisecond)
	disp := oled.New(i2c, 0x3C)
	disp.Init()
	return i2c, disp
}

// Show 清屏并写入前 4 行文本（不刷新）。
func Show(disp *oled.Device, a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
}

// Banner 清屏、写入 4 行文本并同步刷屏。
func Banner(disp *oled.Device, a, b, c, d string) {
	Show(disp, a, b, c, d)
	disp.Flush()
}

// FlushWait 启动一次异步 DMA 刷屏并等待完成。
func FlushWait(disp *oled.Device) bool {
	ok := disp.FlushAsync()
	disp.WaitIdle()
	return ok
}

// TryFlush 非阻塞刷屏；DMA 超过 100ms 仍 Busy 则 AbortDMA 防止锁死。
func TryFlush(disp *oled.Device, lastFlushMs *int64, nowMs, intervalMs int64) {
	if disp.Busy() {
		if *lastFlushMs != 0 && nowMs-*lastFlushMs >= 100 {
			oled.AbortDMA()
		} else {
			return
		}
	}
	if nowMs-*lastFlushMs < intervalMs {
		return
	}
	if disp.FlushAsync() {
		*lastFlushMs = nowMs
	}
}
