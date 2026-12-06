// Command akeman 是 AkeMan（PCB V2 完整版）固件入口：阿克曼底盘 + PCA9685
// 转向舵机、五路循迹、前向红外、扫描式 HC-SR04 声呐、MPU6050 偏航陀螺和
// PS2 手柄。
// 时序：全部工作跑在单一 10ms 主循环里（含 IWDG 硬件看门狗喂狗）；唯一额外的
// goroutine 只把 UART 字节解码成协议帧，I2C/UART 写都发生在主循环。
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
	// 上电第一时间拉低 TB6612 方向脚，避免 1.6s BootSequence 期间引脚浮空导致电机微动。
	for _, p := range [...]machine.Pin{pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	apprun.BootSequence(uart, led, "\r\n[STM32] AkeMan firmware booting\r\n")

	setup()
	configurePS2()
	calibrateMPU()

	appState = control.NewState(cfg)
	go uartReceiverTask(&appMailbox)

	// 硬件看门狗放在启动校准之后开启：标称 1500ms（按 STM32F103 LSI 最快 60kHz 仍保证 ≥1000ms 余量）。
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

		// 在 HandleBatch 之后、control.Update 之前快照状态：同批 [SetMode/SetReady, Action]
		// 的合法动作应执行，仅当 control.Update 内部发生模式/武装变化（如 PS2/超时/堵转）时抑制动作。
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
