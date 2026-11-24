// OLED 板级回归：firmware/drivers/oled（DMA + 双缓冲）+ i2cbus 控制优先。
//
// 接线：I2C1 PB6/PB7，SSD1306 0x3C，UART1@115200，LED=PC13
//
// 阶段覆盖（防旧 bug / API 回归）：
//
//	 0 Init        RecoverI2C + Init 阻塞黑屏
//	 1 Flush       同步 Flush，数字应跳动
//	 2 AsyncIdle   FlushAsync+WaitIdle，不抢占
//	 3 RowsBytes   8 行 + ShowLineBytes + 超长截断
//	 4 Pixels      SetPixel 边框/对角线/棋盘
//	 5 BusyDrop    Busy 时再次 FlushAsync 必须 false
//	 6 LockFail    RunControl 占锁时 FlushAsync 必须 false
//	 7 Preempt     每 8 帧 RunControl 打断 DMA，再 Flush 恢复
//	               （旧 bug：每帧立刻 Abort → 屏永远停在上一阶段）
//	 8 Live        持续 preempt 循环（板测可长时间挂机）
//
//		./firmware/examples/oled/flash.sh
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/drivers/i2cbus"
	"github.com/zombie-k/tinygo/firmware/drivers/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

var (
	uart *machine.UART
	led  machine.Pin
	disp *oled.Device
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	time.Sleep(200 * time.Millisecond)

	uart = machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led = pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	log("oled: boot; RecoverI2C + Init")
	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	disp = oled.New(i2c, 0x3C)
	disp.Init() // 内部 Flush 黑屏
	log("oled: init OK; DMA+dblbuf; control>display")

	phaseFlush()
	phaseAsyncIdle()
	phaseRowsBytes()
	phasePixels()
	phaseBusyDrop()
	phaseLockFail()
	phasePreemptBurst()
	phaseLive()
}

// ---- phase 1：同步 Flush ----

func phaseFlush() {
	log("phase1 Flush: begin")
	for n := 0; n < 16; n++ {
		draw("phase1 Flush", "n="+itoa(n), "blocking", "must tick")
		disp.Flush()
		if disp.Busy() {
			fail("phase1: Busy after Flush")
		}
		blink()
		log("p1 n=" + itoa(n) + " busy=" + yn(disp.Busy()))
		time.Sleep(60 * time.Millisecond)
	}
	log("phase1 Flush: OK")
}

// ---- phase 2：FlushAsync + WaitIdle ----

func phaseAsyncIdle() {
	log("phase2 AsyncIdle: begin")
	for n := 0; n < 24; n++ {
		draw("phase2 AsyncIdle", "n="+itoa(n), "no preempt", "WaitIdle")
		ok := flushWait()
		if !ok {
			fail("phase2: FlushAsync returned false while idle")
		}
		if disp.Busy() {
			fail("phase2: Busy after WaitIdle")
		}
		blink()
		log("p2 n=" + itoa(n) + " flush=" + yn(ok))
		time.Sleep(50 * time.Millisecond)
	}
	log("phase2 AsyncIdle: OK")
}

// ---- phase 3：8 行 + ShowLineBytes + 截断 ----

func phaseRowsBytes() {
	log("phase3 RowsBytes: begin")
	disp.Clear()
	var buf [32]byte
	for row := 0; row < 8; row++ {
		line := buf[:0]
		line = append(line, "row"...)
		line = textfmt.AppendItoa(line, row)
		line = append(line, ' ')
		line = append(line, "ABCDEFGHIJKLMNOPQRSTUVWXYZ012345"...) // 超宽，应截断
		disp.ShowLineBytes(row, line)
	}
	disp.Flush()
	time.Sleep(400 * time.Millisecond)

	// 非法行应忽略、不崩
	disp.ShowLine(-1, "bad")
	disp.ShowLine(8, "bad")
	disp.ShowLineBytes(99, []byte("bad"))
	disp.Flush()
	log("phase3 RowsBytes: OK (check 8 rows + truncation)")
	time.Sleep(300 * time.Millisecond)
}

// ---- phase 4：SetPixel 几何 ----

func phasePixels() {
	log("phase4 Pixels: begin")

	disp.Clear()
	drawBorder()
	disp.ShowLine(3, "border")
	disp.Flush()
	time.Sleep(350 * time.Millisecond)

	disp.Clear()
	drawDiag()
	disp.ShowLine(3, "diagonal")
	disp.Flush()
	time.Sleep(350 * time.Millisecond)

	disp.Clear()
	drawChecker()
	disp.ShowLine(0, "checker")
	disp.Flush()
	time.Sleep(350 * time.Millisecond)

	// 越界像素应被裁掉
	disp.SetPixel(-1, -1, true)
	disp.SetPixel(oled.WIDTH, oled.HEIGHT, true)
	disp.SetPixel(oled.WIDTH-1, oled.HEIGHT-1, true)
	disp.Flush()
	log("phase4 Pixels: OK")
}

// ---- phase 5：Busy 时丢帧 ----

func phaseBusyDrop() {
	log("phase5 BusyDrop: begin")
	draw("phase5 BusyDrop", "start DMA", "2nd FlushAsync", "must false")
	if !disp.FlushAsync() {
		fail("phase5: first FlushAsync failed")
	}
	if !disp.Busy() {
		// 极快完成时仍再试一次，保证覆盖
		draw("phase5 BusyDrop", "retry start", "", "")
		_ = disp.FlushAsync()
	}
	second := disp.FlushAsync()
	disp.WaitIdle()
	if second {
		fail("phase5: FlushAsync while Busy returned true")
	}
	log("phase5 BusyDrop: OK second=" + yn(second))
	time.Sleep(200 * time.Millisecond)
}

// ---- phase 6：控制占锁 → FlushAsync 失败 ----

func phaseLockFail() {
	log("phase6 LockFail: begin")
	disp.WaitIdle()
	held := false
	failedOK := false
	i2cbus.RunControl(func() {
		held = i2cbus.Busy()
		draw("phase6 LockFail", "lock held", "FlushAsync?", "")
		ok := disp.FlushAsync()
		failedOK = !ok
		log("p6 under-lock flush=" + yn(ok) + " bus=" + yn(held))
		time.Sleep(200 * time.Microsecond)
	})
	if !failedOK {
		fail("phase6: FlushAsync succeeded under RunControl lock")
	}
	// 锁释放后应能刷
	draw("phase6 LockFail", "lock free", "recover Flush", "OK")
	disp.Flush()
	if disp.Busy() {
		fail("phase6: Busy after recover Flush")
	}
	log("phase6 LockFail: OK")
	time.Sleep(200 * time.Millisecond)
}

// ---- phase 7：抢占后恢复（旧 Abort 卡死回归） ----

func phasePreemptBurst() {
	log("phase7 Preempt: begin")
	preempts := 0
	for n := 0; n < 48; n++ {
		draw("phase7 Preempt", "n="+itoa(n), "preempts="+itoa(preempts), "ctrl>oled")
		flushed := disp.FlushAsync()

		if n%8 == 0 {
			wasBusy := disp.Busy()
			i2cbus.RunControl(func() {
				time.Sleep(100 * time.Microsecond)
			})
			if wasBusy {
				preempts++
			}
			// 抢占后阻塞刷干净帧，避免残帧
			draw("phase7 Preempt", "n="+itoa(n), "preempts="+itoa(preempts), "recovered")
			disp.Flush()
		} else {
			disp.WaitIdle()
		}

		blink()
		log("p7 n=" + itoa(n) + " flush=" + yn(flushed) + " preempts=" + itoa(preempts))
		time.Sleep(40 * time.Millisecond)
	}
	if preempts == 0 {
		log("phase7 Preempt: WARN no in-flight preempt observed (timing)")
	} else {
		log("phase7 Preempt: OK preempts=" + itoa(preempts))
	}
}

// ---- phase 8：挂机循环 ----

func phaseLive() {
	log("phase8 Live: looping (preempt every 8 frames)")
	preempts := 0
	for n := 0; ; n++ {
		draw("phase8 Live", "n="+itoa(n), "preempts="+itoa(preempts), "hang OK")
		flushed := disp.FlushAsync()
		if n%8 == 0 {
			wasBusy := disp.Busy()
			i2cbus.RunControl(func() {
				time.Sleep(100 * time.Microsecond)
			})
			if wasBusy {
				preempts++
			}
			draw("phase8 Live", "n="+itoa(n), "preempts="+itoa(preempts), "recovered")
			disp.Flush()
		} else {
			disp.WaitIdle()
		}
		blink()
		if n%16 == 0 {
			log("p8 n=" + itoa(n) + " flush=" + yn(flushed) + " preempts=" + itoa(preempts))
		}
		time.Sleep(50 * time.Millisecond)
	}
}

// ---- helpers ----

func draw(l0, l1, l2, l3 string) {
	disp.Clear()
	disp.ShowLine(0, l0)
	disp.ShowLine(1, l1)
	if l2 != "" {
		disp.ShowLine(2, l2)
	}
	if l3 != "" {
		disp.ShowLine(3, l3)
	}
}

func flushWait() bool {
	ok := disp.FlushAsync()
	disp.WaitIdle()
	return ok
}

func drawBorder() {
	for x := int16(0); x < oled.WIDTH; x++ {
		disp.SetPixel(x, 0, true)
		disp.SetPixel(x, oled.HEIGHT-1, true)
	}
	for y := int16(0); y < oled.HEIGHT; y++ {
		disp.SetPixel(0, y, true)
		disp.SetPixel(oled.WIDTH-1, y, true)
	}
}

func drawDiag() {
	for i := int16(0); i < oled.HEIGHT; i++ {
		disp.SetPixel(i*2, i, true) // 128/64 → 斜率 2
		disp.SetPixel(oled.WIDTH-1-i*2, i, true)
	}
}

func drawChecker() {
	for y := int16(0); y < oled.HEIGHT; y++ {
		for x := int16(0); x < oled.WIDTH; x++ {
			if ((x>>3)+(y>>3))&1 == 0 {
				disp.SetPixel(x, y, true)
			}
		}
	}
}

func blink() { led.Set(!led.Get()) }

func log(s string) {
	uart.Write([]byte(s))
	uart.Write([]byte("\r\n"))
}

func fail(s string) {
	log("FAIL: " + s)
	if disp != nil {
		draw("FAIL", s, "LED blink", "check UART")
		disp.Flush()
	}
	for {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
}

func itoa(v int) string { return textfmt.Itoa(v) }

func yn(v bool) string {
	if v {
		return "1"
	}
	return "0"
}
