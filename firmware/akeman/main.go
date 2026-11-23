// Command akeman 是 AkeMan（PCB V2 完整版）固件入口：阿克曼底盘 + PCA9685
// 转向舵机、五路循迹、前向红外、扫描式 HC-SR04 声呐、MPU6050 偏航陀螺和
// PS2 手柄。
// 时序：全部工作跑在单一 10ms 主循环里；唯一额外的 goroutine 只把 UART 字节
// 解码成协议帧，I2C/UART 写都发生在主循环。
// 单位：控制量 [-100,100]，舵机脉宽 ns，距离 mm，yaw 0.01°，时间 ms。
// 安全边界：电机输出经 Armed && !Failsafe 门控；未武装/失锁时转向与声呐回到
// 安全中位，上位机舵机覆盖只在允许调参时生效，且 Stop/SELECT 总是清除覆盖。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/comm"
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

var (
	// hw 同时被 ui.Draw 读取；Draw 只读快照，绝不直接访问 I2C。
	hw *hardware

	uart = pins.UART
	led  = pins.LED
)

// init 在 main 之前释放 JTAG 引脚（PA15/PB3/PB4 给循迹用）、配置 UART1
// 115200 8N1 与板载 LED，并先点亮 LED 作为上电指示。
func init() {
	board.DisableJTAG()

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

// main 完成上电指示、DWT 时基、外设构造、PS2 握手与 MPU 校准，然后进入
// 固定 10ms 的控制循环。每拍顺序固定：ReadInputs → 最多取 4 帧 →
// comm.HandleBatch → control.Update → ApplyDrive → Actions → 回复 →
// PS2 慢恢复 → 100ms 遥测 → 显示。
func main() {
	// 等电源与串口稳定，确保复位后的第一行启动日志能被抓到。
	time.Sleep(time.Second)
	// 六次翻转 = 3 个完整闪烁，表示固件已启动；无串口时也可目视确认。
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n[STM32] AkeMan firmware booting\r\n"))

	// DWT 是超声回波计时和 PS2 位操作的时基。启用失败只记录、不阻断启动：
	// 超声会退化为无数据，PS2 快读也不会有有效时序。
	if dwt.Enable() {
		uart.Write([]byte("[STM32] DWT enabled\r\n"))
	}

	hw = newHardware()
	// 手柄缺失不致命：车辆保持未武装，慢路径会每秒重试握手。
	hw.configurePS2()
	// MPU 校准会阻塞约 2 秒并要求车体静止；失败则本次上电放弃 IMU。
	hw.calibrateMPU()

	// 纯控制状态：未武装、速度档 0、遥测默认开启。
	st := control.NewState(cfg)

	// SPSC 邮箱：UART 接收 goroutine 是唯一生产者，主循环是唯一消费者。
	var mailbox protocol.Mailbox
	// 命令处理器保存 Link 心跳与锁存驾驶命令，仅主循环调用。
	handler := comm.NewHandler()
	// 唯一的额外 goroutine：只解码与入队，见 uartReceiverTask。
	go uartReceiverTask(&mailbox)

	// 用 time.Sleep 截止时间网格实现固定 10ms 节拍，而不是 time.Ticker：
	// Ticker 的 time.Time 通道会拉入 zoneinfo/格式化运行时，在本目标上超出
	// flash 预算。落后超过一个周期时丢弃错过的拍并从当前时刻重建网格（等价于
	// 容量为 1 的 ticker 只保留一个待处理 tick），循环绝不突发补拍。
	start := time.Now()
	period := 10 * time.Millisecond
	next := start

	var tick uint32                                // 10ms 拍计数，用于取模分频；回绕只让采样相位错一拍
	lastTelemetryMs := int64(-telemetryIntervalMs) // 负初值让首拍就发一次遥测

	for {
		// 先推进到下一网格点；若已落后超过一拍，直接从当前时刻重开网格。
		next = next.Add(period)
		if d := next.Sub(time.Now()); d > 0 {
			time.Sleep(d)
		} else if d <= -period {
			next = time.Now().Add(period)
		}
		nowMs := time.Now().Sub(start).Milliseconds()

		// 1) 采样：按 tick 分频读取 PS2/IR/声呐/MPU/编码器，并取本次快照。
		//    周期：PS2/IR/超声/编码器 50ms，循迹每拍（10ms），MPU 20ms；
		//    编码器增量供 50ms 速度环。分频常量见 config.go。
		in := hw.ReadInputs(tick, nowMs)

		// 2) 命令：固定 4 槽数组避免分配，多余帧留在邮箱下一拍处理。
		//    HandleBatch 只通过 control API 修改 st，并给出本拍 Host 快照，
		//    供 UpdateSafety 判定 Link 心跳与锁存驾驶。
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
		// 记下“本拍开始”的武装/模式，必须在 comm 处理之前：上位机 SetMode/
		// SetReady 与 PS2 SELECT/START/模式键都算状态迁移，同批动作若在迁移
		// 前被接受，就不能在迁移后执行。
		prevArmed, prevMode := st.Armed, st.Mode

		batch := handler.HandleBatch(frames[:n], &st, cfg, nowMs)
		in.Host = batch.Host
		// 上位机 Stop 是本拍最终语义：同拍 START 不得重新武装。
		in.SuppressStart = batch.Stop

		// 3) 控制：先跑安全状态机，再处理 PS2 按键/模式；SELECT、模式键或
		//    Link 超时可能在同一拍内 disarm/切模式。
		frame := control.Update(&st, in, cfg, nowMs)

		// 4) 执行器：先处理操作员的停车意图，再写驾驶帧，最后执行本批延迟
		//    动作，让上位机舵机命令覆盖本拍的安全回中。
		//
		//    上位机 Stop 与 PS2 SELECT 总是让主机舵机覆盖失效，包括车辆已处于
		//    FailsafeDisarmed 时的重复 Stop/重复 SELECT：操作员按停车就是要求
		//    回到安全姿态，不能因为本拍没有状态迁移而保留之前调过的位置。
		//    只要本拍武装状态或模式发生变化（任一方向：SELECT/模式键/Link
		//    超时导致的 disarm，START/SetReady 导致的 arm，模式切换），整批
		//    动作丢弃：它们是在状态迁移前被接受的，执行会在安全回中之后再次
		//    转动舵机，或在刚武装的车上留下潜在的主机覆盖；未武装时接受的
		//    调参动作尤其不能在同拍 START 之后执行。转向动作还会在已 disarm
		//    的车上重新锁存持久的主机覆盖。重复 Stop/SELECT（无状态迁移）
		//    同样丢弃本批动作：停车意图优先于同拍接受的调参动作。
		stopped := batch.Stop || frame.Flags&control.FlagStopped != 0
		if stopped {
			hw.clearHostOverrides()
		}
		hw.ApplyDrive(&st, frame)
		if !stopped && st.Armed == prevArmed && st.Mode == prevMode {
			for i := 0; i < batch.ActionN; i++ {
				hw.ApplyAction(batch.Actions[i])
			}
		}

		// 5) 回复：主循环是唯一 UART 写者，接收 goroutine 只读。
		for i := 0; i < batch.ReplyN; i++ {
			if batch.Replies[i].Valid {
				hw.writeFrame(batch.Replies[i].Frame)
			}
		}

		// 6) PS2 慢恢复：仅在未武装时、最多每秒一次重跑握手，不打断
		//    50ms 快读路径。
		hw.servicePS2Recovery(nowMs, st.Armed)

		// 7) 遥测：每 100ms 一帧；seq 是 uint8，自然回绕。
		if nowMs-lastTelemetryMs >= telemetryIntervalMs {
			lastTelemetryMs = nowMs
			if st.TelemetryEnabled {
				hw.SendTelemetry(&st, hw.telemetrySeq)
				hw.telemetrySeq++
			}
		}

		// 8) 显示：放在控制与通信之后，避免慢 I2C 拖延本拍输入/执行器。
		//    每 250ms 重绘整屏，每 20ms 最多刷新一个脏页。
		hw.ServiceDisplay(nowMs, &st)

		// tick 自增放在最后；uint32 回绕只会让分频相位错开一拍。
		tick++
	}
}

// uartReceiverTask 是唯一的 UART 读者，也是邮箱的唯一生产者。它只做
// Decoder.Feed 与 Mailbox.Push：不碰硬件、不写 UART、不读控制状态，从而
// 与主循环没有共享可变状态。没有字节时睡 1ms，避免忙等。
func uartReceiverTask(mailbox *protocol.Mailbox) {
	decoder := protocol.NewDecoder()
	for {
		if uart.Buffered() == 0 {
			time.Sleep(time.Millisecond)
			continue
		}
		b, err := uart.ReadByte()
		if err != nil {
			time.Sleep(time.Millisecond)
			continue
		}
		if f, ok := decoder.Feed(b); ok {
			mailbox.Push(f)
		}
	}
}
