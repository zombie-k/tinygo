//go:build tinygo

// Command follow 是行人跟随的差速固件。它组装现有的电机、超声、红外、PS2
// 和 PCA9685 舵机，不改 akeman、arcade、tt，也不改 control.Update 的 Link 路径。
//
// 云台有两个自由度：俯仰执行树莓派发来的 Steering.SetAngle，水平通道每拍锁在
// 中位脉宽，不做搜索。超声舵机锁在正前方，前进门控只用这一路。图像不进 STM32。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

var (
	uart = pins.UART
	led  = pins.LED
)

func init() {
	board.DisableJTAG()
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	time.Sleep(time.Second)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n[STM32] follow firmware booting\r\n"))
	if dwt.Enable() {
		uart.Write([]byte("[STM32] DWT enabled\r\n"))
	}

	setup()
	configurePS2()

	st := control.NewState(cfg)
	var mailbox protocol.Mailbox
	handler := comm.NewHandler()
	go uartReceiverTask(&mailbox)

	start := time.Now()
	period := 10 * time.Millisecond
	next := start
	var tick uint32
	lastTelemetryMs := int64(-TELEMETRY_INTERVAL_MS)

	for {
		next = next.Add(period)
		if d := next.Sub(time.Now()); d > 0 {
			time.Sleep(d)
		} else if d <= -period {
			next = time.Now().Add(period)
		}
		nowMs := time.Now().Sub(start).Milliseconds()
		in := ReadInputs(tick, nowMs)

		var frames [4]protocol.Frame
		n := 0
		for n < len(frames) {
			f, ok := mailbox.Pop()
			if !ok {
				break
			}
			frames[n] = f
			n++
		}
		prevArmed, prevMode := st.Armed, st.Mode
		batch := handler.HandleBatch(frames[:n], &st, cfg, nowMs)
		in.Host = batch.Host
		in.SuppressStart = batch.Stop

		// 门控改的是这一拍交给 Update 的油门，不改 comm 里锁存的原命令。
		// 下一拍若障碍还在，会再次收紧。速度环因此看到的是已经收过的轮速目标。
		obstacle := false
		if st.Mode == control.MODE_LINK && in.Host.DriveSet && !in.Host.WheelSet {
			th, turn, hit := GateDrive(in.Host.Throttle, in.Host.Turn,
				in.IRLeft, in.IRRight, in.SonarMM, in.SonarValid,
				cfg.IRThrottleLimit, cfg.ObstacleDistThresholdMM)
			in.Host.Throttle = th
			in.Host.Turn = turn
			obstacle = hit
		}

		frame := control.Update(&st, in, cfg, nowMs)
		if obstacle {
			frame.Flags |= control.FLAG_OBSTACLE
		}

		stopped := batch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		if stopped {
			clearHostPitch()
		}
		ApplyDrive(&st, frame)
		if !stopped && st.Armed == prevArmed && st.Mode == prevMode {
			for i := 0; i < batch.ActionN; i++ {
				ApplyAction(batch.Actions[i])
			}
		}
		if batch.ReplyN > 0 {
			flushReplies(&batch)
		}
		servicePS2Recovery(nowMs, st.Armed)
		if nowMs-lastTelemetryMs >= TELEMETRY_INTERVAL_MS {
			lastTelemetryMs = nowMs
			if st.TelemetryEnabled {
				SendTelemetry(&st, telemetrySeq)
				telemetrySeq++
			}
		}
		ServiceDisplay(nowMs, &st)
		// PC13 低电平点亮。启动六次翻转结束后灯是灭的，电源灯会一直亮，
		// 看起来像没跑起来。主循环每 500ms 翻一次，作为还活着的指示。
		if tick%50 == 0 {
			led.Set(!led.Get())
		}
		tick++
	}
}
