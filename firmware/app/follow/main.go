//go:build tinygo

// Command follow 是行人跟随的差速固件：组装电机、超声（三点中值滤波）、红外、
// PS2、PCA9685 云台与共享 apprun 运行时，并启用 IWDG 硬件看门狗。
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
	apprun.BootSequence(uart, led, "\r\n[STM32] follow firmware booting\r\n")

	setup()
	configurePS2()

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

		// 门控改的是这一拍交给 Update 的油门/轮速，不改 comm 里锁存的原命令。
		// DriveSet 与 WheelSet 均须过门控，避免直控轮速绕过超声急停与前向 IR 保护。
		obstacle := false
		if appState.Mode == control.MODE_OFFBOARD {
			if in.Host.WheelSet {
				l, r, hit := GateWheel(in.Host.Left, in.Host.Right,
					in.IRLeft, in.IRRight, in.SonarMM, in.SonarValid,
					cfg.IRThrottleLimit, cfg.ObstacleDistThresholdMM)
				in.Host.Left = l
				in.Host.Right = r
				obstacle = hit
			} else if in.Host.DriveSet {
				th, turn, hit := GateDrive(in.Host.Throttle, in.Host.Turn,
					in.IRLeft, in.IRRight, in.SonarMM, in.SonarValid,
					cfg.IRThrottleLimit, cfg.ObstacleDistThresholdMM)
				in.Host.Throttle = th
				in.Host.Turn = turn
				obstacle = hit
			}
		}

		prevArmed, prevMode := appState.Armed, appState.Mode
		frame := control.Update(&appState, in, cfg, nowMs)
		if obstacle {
			frame.Flags |= control.FLAG_OBSTACLE
		}

		stopped := appBatch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		if stopped {
			clearHostOverrides()
		} else if appState.Failsafe || (appState.Mode != control.MODE_OFFBOARD && appState.Mode != control.MODE_RC) {
			clearHostGimbal()
		}
		ApplyDrive(&appState, frame)
		if !stopped && appState.Armed == prevArmed && appState.Mode == prevMode {
			for i := 0; i < appBatch.ActionN; i++ {
				ApplyAction(appBatch.Actions[i])
			}
		}
		if appBatch.ReplyN > 0 {
			flushReplies(&appBatch)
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
