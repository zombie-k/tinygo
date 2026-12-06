// Command tt 是两轮 TT 马达固件入口：与 AkeMan 同一自研 PCB，差速混控、
// 开环油门（无编码器）、五路循迹、前向红外、扫描式 HC-SR04、MPU6050、
// PS2 手柄；PCA9685 只驱动超声扫描舵机（无前轮转向）。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

var (
	uart = pins.UART
	led  = pins.LED

	// 常驻状态与收发缓冲放在静态 BSS，避免压入主 goroutine 栈帧。
	appState   control.State
	appMailbox protocol.Mailbox
	appHandler comm.Handler
	appFrames  [comm.MAX_BATCH]protocol.Frame
	appBatch   comm.Batch
)

func init() {
	board.DisableJTAG()
	for _, p := range [...]machine.Pin{pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	apprun.BootSequence(uart, led, "\r\n[STM32] TT firmware booting\r\n")

	setup()
	configurePS2()
	calibrateMPU()

	appState = control.NewState(cfg)
	go uartReceiverTask(&appMailbox)

	// 标称 1500ms（按 STM32F103 LSI 最快 60kHz 仍保证 ≥1000ms 余量）。
	board.EnableWatchdog(1500)

	grid := apprun.NewTickGrid(10 * time.Millisecond)
	var tick uint32
	lastTelemetryMs := int64(-TELEMETRY_INTERVAL_MS)

	for {
		nowMs := grid.Next()
		board.FeedWatchdog()

		in := ReadInputs(tick, nowMs)

		n := apprun.DrainMailbox(&appMailbox, &appFrames)

		appHandler.HandleBatchInto(&appBatch, appFrames[:n], &appState, cfg, nowMs)
		in.Host = appBatch.Host
		in.SuppressStart = appBatch.Stop

		prevArmed, prevMode := appState.Armed, appState.Mode
		frame := control.Update(&appState, in, cfg, nowMs)

		stopped := appBatch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		if stopped {
			clearHostOverrides()
		}
		ApplyDrive(&appState, frame)
		if !stopped && appState.Armed == prevArmed && appState.Mode == prevMode {
			for i := 0; i < appBatch.ActionN; i++ {
				ApplyAction(appBatch.Actions[i])
			}
		}

		for i := 0; i < appBatch.ReplyN; i++ {
			if appBatch.Replies[i].Valid {
				writeFrame(appBatch.Replies[i].Frame)
			}
		}

		servicePS2Recovery(nowMs, appState.Armed)

		if nowMs-lastTelemetryMs >= TELEMETRY_INTERVAL_MS {
			lastTelemetryMs = nowMs
			if appState.TelemetryEnabled {
				SendTelemetry(&appState, telemetrySeq)
				telemetrySeq++
			}
		}

		ServiceDisplay(nowMs, &appState)

		if tick%50 == 0 {
			led.Set(!led.Get())
		}
		tick++
	}
}
