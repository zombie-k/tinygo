//go:build tinygo

// Package runtime 是 STM32F103C8T6 双车裸机单协程实时运行时底座。
//
// 职责与不变量：
//   - 单协程 10ms 固定节拍调度（采样 -> 排空 USART1 RX/路由 -> 100Hz 控制 -> 统一写执行器 -> 遥测/OLED/PS2 -> IWDG 喂狗）；
//   - USART1 采用中断 RX 环直抽 + DMA1_Ch4 128B 非阻塞发送环（主循环单拍 <20 µs，零额外协程栈）；
//   - I2C1 防饥饿调度：每 20ms 完成 MPU6050 2B 突发读与舵机输出后紧接发起 1 页 129B OLED DMA（2.90 ms ≪ 19 ms 空窗）；
//   - 全链路静态 BSS 容器、纯 32 位时间戳与零堆分配，严禁引入 fmt / float64 / 反射。
package runtime

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

const (
	ps2ReadTicks      uint32 = 5 // 50ms：PS2 非阻塞快读
	irReadTicks       uint32 = 5 // 50ms：前向 IR 轮询
	sonarTriggerTicks uint32 = 6 // 60ms：HC-SR04 触发周期
	mpuUpdateTicks    uint32 = 2 // 20ms：MPU6050 2B 突发读 + 紧接 1 页 OLED DMA
	speedLoopTicks    uint32 = 5 // 50ms：固定速度闭环与开环斜坡节拍

	ps2ReconfigIntervalMs uint32 = 1000
	ps2FailLimit          uint8  = control.PS2_FAIL_LIMIT
	telemetryIntervalMs   uint32 = 100
	drawIntervalMs        uint32 = 250
	dmaAbortMs            uint32 = 50 // 单页 DMA 正常仅 2.9ms，50ms 即判异常强断
	mpuCalibrateDelayMs   uint32 = 2000
	sonarServoBaseMs      uint32 = 20
	sonarServoMsPerDeg    uint32 = 2
	sonarMuteMaxMs        uint32 = 220
)

// AppSpec 声明一辆车的完整硬件能力与实车标定参数（静态实例，零堆分配）。
type AppSpec struct {
	Name       string
	Version    string
	BootBanner string

	Pins         board.Pins
	Config       control.Config
	MotorCalib   motor.Calib
	MotorHasSTBY bool

	PauseOLEDOnAvoid bool

	IMUYawAxis uint8
	IMUYawSign int32 // 统一约定：经 IMUYawSign 修正后 CCW 左转为正
}

// App 是双车 STM32 固件统一的静态单协程运行时容器（包级 BSS，零堆分配）。
type App struct {
	State       control.State
	Decoder     protocol.Decoder
	Mailbox     protocol.Mailbox
	Handler     comm.Handler
	Frames      [comm.MAX_BATCH]protocol.Frame
	Batch       comm.Batch
	Peripherals Peripherals
}

// EarlyInit 执行上电最早初始化：关闭 JTAG、拉低电机方向脚防微动、配置 USART1 与 LED。
func EarlyInit(pins board.Pins) {
	board.DisableJTAG()
	for _, p := range [...]machine.Pin{pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}
	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
}

// BootSequence 等待电源稳定、LED 闪烁自检、打印复位原因并启用 DWT。
//
//go:noinline
func BootSequence(uart *machine.UART, led machine.Pin, banner string) {
	time.Sleep(time.Second)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	_, _ = uart.Write([]byte(banner))
	_, _ = uart.Write([]byte("[STM32] reset="))
	_, _ = uart.Write([]byte(board.TakeResetReason()))
	_, _ = uart.Write([]byte("\r\n"))
	if dwt.Enable() {
		_, _ = uart.Write([]byte("[STM32] DWT enabled\r\n"))
	}
}

// CalibrateMPU 执行 MPU6050 上电探测与静止零偏校准（经 i2cbus 仲裁并在失败时清理 I2C1 防连带锁死 OLED）。
//
//go:noinline
func CalibrateMPU(uart *machine.UART, mpu *mpu6050.Dev, delayMs uint32) bool {
	if mpu == nil {
		_, _ = uart.Write([]byte("[STM32] MPU6050 absent; IMU off\r\n"))
		return false
	}
	if i2cbus.EnterControl() {
		mpu.UpdateAt(0)
		if !mpu.Healthy() {
			recoverI2C1IfStuck()
		}
		i2cbus.LeaveControl()
	}
	if !mpu.Healthy() {
		_, _ = uart.Write([]byte("[STM32] MPU6050 not responding; IMU off\r\n"))
		return false
	}
	_, _ = uart.Write([]byte("[STM32] MPU6050 calibrating in 2s; keep still\r\n"))
	time.Sleep(time.Duration(delayMs) * time.Millisecond)
	if i2cbus.EnterControl() {
		mpu.Calibrate()
		if !mpu.Healthy() {
			recoverI2C1IfStuck()
		}
		i2cbus.LeaveControl()
	}
	if !mpu.Healthy() {
		_, _ = uart.Write([]byte("[STM32] MPU6050 calibration failed; IMU off\r\n"))
		return false
	}
	_, _ = uart.Write([]byte("[STM32] MPU6050 calibrated\r\n"))
	return true
}

// TickGrid 用 time.Sleep 截止时间网格驱动 10ms 主循环，并通过 DWT CYCCNT 维护单调 uint32 毫秒时钟，
// 彻底规避 time.Duration.Milliseconds() 引入的 64 位软除法（__aeabi_ldivmod）。
type TickGrid struct {
	next      time.Time
	period    time.Duration
	lastCycle uint32
	remUs     uint32
	nowMs     uint32
}

// NewTickGrid 以当前时刻为起点构造固定周期网格。
func NewTickGrid(period time.Duration) TickGrid {
	return TickGrid{
		next:      time.Now(),
		period:    period,
		lastCycle: dwt.Get(),
	}
}

// Next 等待至下一网格点并返回单调 uint32 毫秒时间戳（纯 32 位运算，零软除）。
func (g *TickGrid) Next() uint32 {
	g.next = g.next.Add(g.period)
	if d := g.next.Sub(time.Now()); d > 0 {
		time.Sleep(d)
	} else if d <= -g.period {
		g.next = time.Now()
	}

	if dwt.IsEnabled() {
		nowCycle := dwt.Get()
		elapsedUs := dwt.CyclesToMicros(nowCycle - g.lastCycle)
		g.lastCycle = nowCycle
		g.remUs += elapsedUs
		ms := g.remUs / 1000
		g.remUs -= ms * 1000
		g.nowMs += ms
	} else {
		g.nowMs += 10
	}
	return g.nowMs
}

// DrainMailboxWithStop 从邮箱弹出最多 MAX_BATCH 帧并独立返回满队带外急停帧。
func DrainMailboxWithStop(mailbox *protocol.Mailbox, dst *[comm.MAX_BATCH]protocol.Frame) (int, protocol.Frame, bool) {
	stopFrame, hasStop := mailbox.TakeEmergencyStopFrame()
	n := 0
	for n < len(dst) {
		f, ok := mailbox.Pop()
		if !ok {
			break
		}
		dst[n] = f
		n++
	}
	if !hasStop {
		stopFrame, hasStop = mailbox.TakeEmergencyStopFrame()
	}
	return n, stopFrame, hasStop
}

// Run 执行完整的上电引导、外设初始化、MPU 校准与单协程 10ms 主控制循环（含 2500ms IWDG）。
// caps 必须由调用方以编译期标量常量传入以触发 TinyGo/LLVM 真 DCE。
func (a *App) Run(caps control.Caps, spec *AppSpec) {
	BootSequence(spec.Pins.UART, spec.Pins.LED, spec.BootBanner)

	control.InitStateWithCaps(&a.State, &spec.Config, caps)
	a.Decoder = protocol.NewDecoder()
	a.Peripherals.Setup(caps, spec, &a.State)
	a.Peripherals.PS2.Configure()
	if caps&control.CAP_IMU != 0 {
		a.Peripherals.MPUCalibrated = CalibrateMPU(spec.Pins.UART, a.Peripherals.MPU, mpuCalibrateDelayMs)
	}

	// 启动非阻塞 USART1 DMA 发送环并排空启动期串口残留噪声（单协程，零第 2 协程栈开销！）
	InitUART1NonBlocking(spec.Pins.UART)
	WriteBytesNonBlocking(spec.Pins.UART, []byte("[STM32] main loop ready\r\n"))

	// 启动 2500ms 独立看门狗（LSI 最快 60kHz 仍留 >=1660ms 安全余量）。
	board.EnableWatchdog(2500)

	grid := NewTickGrid(10 * time.Millisecond)
	var (
		tick            uint32
		telemetrySeq    uint8
		lastTelemetryMs uint32
		hasTelemetry    bool
	)

	for {
		nowMs := grid.Next()
		ServiceUART1TX()
		a.Peripherals.Disp.ServiceWatchdog(nowMs, dmaAbortMs)

		// === 步骤 1：采样全部启用传感器 ===
		a.Peripherals.ReadInputs(caps, spec, tick, nowMs)

		// === 步骤 2：排空 UART1 中断 RX 环、路由 Protocol v2 命令并执行预控制动作 ===
		DrainUART1RX(spec.Pins.UART, &a.Decoder, &a.Mailbox)
		n, extraStop, hasExtraStop := DrainMailboxWithStop(&a.Mailbox, &a.Frames)
		batchPrevMode := a.State.Mode
		a.Handler.HandleBatchWithStopInto(&a.Batch, a.Frames[:n], extraStop, hasExtraStop, &a.State, &spec.Config, caps, nowMs)
		if a.State.Mode != batchPrevMode && caps&control.CAP_GIMBAL != 0 {
			a.State.Gimbal.Center(spec.Config.Gimbal)
		}
		if !a.Batch.Stop {
			for i := 0; i < a.Batch.ActionN; i++ {
				a.Peripherals.ApplyPreControlAction(caps, spec, &a.State, &a.Batch.Actions[i])
			}
		}
		for i := 0; i < a.Batch.ReplyN; i++ {
			if a.Batch.Replies[i].Valid {
				WriteFrame(spec.Pins.UART, a.Batch.Replies[i].Frame)
			}
		}
		a.Peripherals.LastInputs.Host = a.Batch.Host
		a.Peripherals.LastInputs.SuppressStart = a.Batch.Stop

		// === 步骤 3：100Hz 控制步进 ===
		frame := control.UpdateWithCaps(&a.State, &a.Peripherals.LastInputs, &spec.Config, caps, nowMs)
		stopped := a.Batch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		centered := frame.Flags&control.FLAG_CENTER_PERIPH != 0
		if stopped || centered {
			a.Peripherals.ClearHostOverrides(caps, spec, &a.State)
		}

		// === 步骤 4：统一写执行器（TB6612 + 独立 PCA9685 通道，绝不同拍双写） ===
		a.Peripherals.ApplyDrive(caps, spec, &a.State, frame, nowMs)

		// === 步骤 5：遥测入环 + I2C1 防饥饿 OLED 单页 DMA + PS2 退避恢复 ===
		if !hasTelemetry || nowMs-lastTelemetryMs >= telemetryIntervalMs {
			lastTelemetryMs = nowMs
			hasTelemetry = true
			if a.State.TelemetryEnabled {
				a.Peripherals.SendTelemetry(caps, spec, &a.State, nowMs, a.Mailbox.TakeOverflow(), telemetrySeq)
				telemetrySeq++
			}
		}

		allowDisplay := !spec.PauseOLEDOnAvoid || a.State.Avoid.Phase == control.AVOID_IDLE
		if a.Peripherals.Disp.ShouldRedraw(nowMs, drawIntervalMs, allowDisplay) {
			DrawOLED(caps, a.Peripherals.Disp.Dev, &a.State, spec, &a.Peripherals)
		}
		// 紧接每 20ms MPU 突发读与执行器写完后发起 1 页 129B OLED DMA（2.90ms ≪ 19ms 空窗，零饥饿）
		if tick%mpuUpdateTicks == 0 {
			a.Peripherals.Disp.FlushOnePageAfterMPU(nowMs, allowDisplay)
		}

		a.Peripherals.PS2.Recover(nowMs, ps2ReconfigIntervalMs, a.State.Mode, a.State.Armed)

		// === 步骤 6：IWDG 喂狗与心跳 LED ===
		board.FeedWatchdog()
		if tick%50 == 0 {
			spec.Pins.LED.Set(!spec.Pins.LED.Get())
		}
		tick++
	}
}
