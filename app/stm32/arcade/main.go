package main

/*
Arcade（差速/街机转向）整车固件设计说明

一、硬件拓扑
  MCU：STM32F103C8T6（Blue Pill，72MHz），TinyGo target=bluepill。
  动力：TB6612FNG 双 H 桥。TIM4 CH3/CH4 输出 20kHz PWM（PB8/PB9），
        左右轮独立调速，靠左右差速转向（没有前轮转向舵机）。
  云台：PCA9685 通道 1 驱动超声波云台；其余通道留作扩展。所有通道
        统一使用 0.5–2.5ms 通用脉宽范围（不存在 TurnServo 窄区间）。
  传感：5 路循迹（第 5 路为 PC14，与 akeman 的 PC1 不同！）、超声波。
  人机：PS2 手柄（软件 SPI）、SSD1306 OLED、UART1（115200 8N1）。
  反馈：左右增量式正交编码器（TIM3/TIM2 硬件编码器模式，4 倍频）。
  本车没有 MPU6050、没有红外，也不支持 Auto 模式：协议中 IMU 命令回
  BadCmd，遥测 ir_mask/yaw 固定 0，SetMode(2) 返回 BadArg。

二、引脚语义（对应下方 var 块）
  PWMA/PWMB       PB8/PB9         TIM4 CH3/CH4，左/右电机 PWM，20kHz
  AIN1/AIN2       PB15/PB14       左电机方向（一高一低决定正反转）
  BIN1/BIN2       PB13/PB12       右电机方向
  EncLA/EncLB     PA6/PA7         左编码器 A/B（TIM3 CH1/CH2）
  EncRA/EncRB     PA1/PA0         右编码器 A/B（TIM2 CH2/CH1）
  trig/echo       PB10/PB11       超声波触发/回响（Echo 下降沿由 DWT 计时）
  clk/sel/cmd/dat PA5/PA4/PA3/PA2 PS2 软件 SPI（SEL 即片选/ATT）
  tracking1..5    PA15/PB3/PB4/PB5/PC14 循迹 1–5，低电平=压线
  注意：PA15/PB3/PB4 默认是 JTAG 引脚，必须先 DisableJTAG()；
        PC13–PC15 非 5V 容忍，PS2 接收器必须用 3.3V 供电。
        两车循迹第 5 路接线不同，固件与车体不能混用。

三、初始化顺序（setup）
  1. 上电延时 1s：等待电源、手柄接收器与总线稳定。
  2. 关 JTAG、配置 UART/LED、尽早启用 DWT（超声、PS2 时序、10ms 节拍）。
  3. I2C 死锁恢复后配置 400kHz，初始化 PCA9685 与 OLED。
  4. TB6612 初始化后立刻 Stop()，确保上电不会因方向引脚悬空而窜车。
  5. 编码器与速度控制器、超声波、循迹、PS2 握手（最多 6 次，失败仅提示）。
  6. 最后写入安全默认值：Manual、ready=false、云台回中、遥测 100ms。
  注意：本车没有 MPU，因此没有 akeman 的开机 2s 静止校准阶段。

四、安全模型（详见 control / speedTick / failSafe）
  - 上电默认 ready=false；DriveAllowed 门控：Manual 必须有 PS2；
    Tracker 在 StopOnLinkLoss=true 时也必须有 PS2；Link 不依赖 PS2，
    但必须每 500ms 收到新指令，否则回 Manual、撤销 ready 并停车。
  - SELECT、System.Stop、Chassis.Stop、Reset 都会置 ready=false、清零
    油门/转向、clearLink，控制/速度环在下一节拍（≤50ms）停车；
    恢复只能重新按 START/SetReady。
  - PS2 掉线清空摇杆缓存并（视配置）撤销 ready，防止旧值猛冲。
  - 速度环堵转锁存 locked 并撤销 ready；必须人工重新使能。
  - DWT 不可用或停摆（连续 1000 次 Tick 失败）进入 failSafe 最小循环：
    不读 PS2、不测距、不控制，只保留 UART 响应与遥测，直至复位。
  - 控制层只产生“油门/转向”并混控成目标轮速百分比，绝不直接写 PWM；
    唯一 PWM 出口是 50ms 速度环，便于统一限幅、斜坡与堵转保护。
*/

import (
	"encoding/binary"
	"time"

	"github.com/zombie-k/tinygo/drivers/gamepad"
	"github.com/zombie-k/tinygo/drivers/motor"
	"github.com/zombie-k/tinygo/drivers/oled"
	"github.com/zombie-k/tinygo/drivers/sonar"
	"github.com/zombie-k/tinygo/drivers/tracking"
	"github.com/zombie-k/tinygo/pkg/car"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/tool"
	"machine"
	"tinygo.org/x/drivers/pca9685"
)

var (
	// 板载外设：UART1 与上位机通信；LED 指示 PS2 连接状态；
	// I2C1 挂 OLED(0x3C) 与 PCA9685(0x40)。
	uart = machine.UART1
	led  = machine.LED
	i2c  = machine.I2C1

	// TB6612：PWMA/PWMB 为 TIM4 两路 PWM（20kHz）；AIN/BIN 为左右电机方向。
	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB15
	AIN2 = machine.PB14
	BIN1 = machine.PB13
	BIN2 = machine.PB12

	// 硬件正交编码器：左轮 TIM3，右轮 TIM2，四倍频计数。
	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	// 超声波：Trig 输出、Echo 输入下拉；回响高电平宽度由 DWT 周期计数测量。
	trig = machine.PB10
	echo = machine.PB11

	// PS2 手柄软件 SPI：clk 时钟、sel 片选、cmd 主机输出、dat 从机输入。
	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2

	// 五路循迹：上拉输入，低电平表示压线；PA15/PB3/PB4 需先关闭 JTAG。
	// 注意第 5 路是 PC14（akeman 为 PC1），接线不同，固件不可直接互换。
	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC14
)

type app struct {
	// cfg 为编译期默认参数；部分参数可经协议覆盖（PID/level 等），
	// 覆盖时同步写回 cfg。
	cfg Config

	// 外设与算法对象（无 MPU/红外/避障，故比 akeman 少若干成员）。
	driver     motor.Driver
	oled       oled.Screen
	servos     pca9685.Dev
	encL       *encoder.HardwareEncoder
	encR       *encoder.HardwareEncoder
	speed      *car.SpeedController
	tracker    tracking.Sensor
	sonar      sonar.Sensor
	ps2        gamepad.Gamepad
	trackerPID *pid.Controller
	dwtOK      bool

	// 运行状态：mode 仅 Manual/Tracker/Link；ready 为用户/上位机使能；
	// conn 为 PS2 在线；level 为 0..MaxLevel 的速度档位（不是 PWM）。
	mode   car.Mode
	ready  bool
	conn   bool
	level  int16
	stickY int16
	stickX int16

	// 控制输出与传感器快照：throttle/turn 为 -100..100；
	// trkErr 约 -200..200；dist 毫米（-1=无有效样本）；
	// speedL/R 由 50ms 速度环写入供遥测/OLED 读取（脉冲/50ms）。
	throttle     int16
	turn         int16
	trkErr       int32
	dist         int32
	lastDistTick int
	speedL       int16
	speedR       int16

	// Link 模式状态：最近一次有效指令时间及最近下发的目标值。
	linkThrottle int16
	linkTurn     int16
	lastLink     time.Time

	// telemetryDiv 单位是 10ms 节拍数（默认 10 → 100ms）；uartCmd 是
	// 解析 goroutine 与主循环之间的有界命令队列。
	telemetrySeq uint8
	telemetryDiv int
	uartCmd      chan protocol.Packet
}

/*
主循环调度（软实时，10ms 基准节拍）

	节拍来源：dwt.NewTicker(10_000) 单位微秒，即 10ms；底层比较 DWT CYCCNT
	硬件周期计数，无内存分配、无 goroutine/timer 依赖。tick%N 用于任务分频。
	Link 超时等到期判断用 time.Now() 真实时间，避免 tick 漂移后时间语义失真；
	距离过期例外地按 tick 计数（>15 节拍）判断，主循环阻塞时可能略滞后，
	仅影响数据新鲜度。

	节拍分配：
	  tick%2  == 0   20ms   control                    —— 控制决策
	  tick%5  == 0   50ms   pollPS2 + 超声 + speedTick —— 手柄、距离、速度环
	  tick%10 == 0  100ms   sendTelemetry（默认；SetTelemetry 可调 10–1000ms）
	  tick%25 == 0  250ms   draw                       —— OLED 刷新

	执行顺序：UART 命令 → PS2/超声 → 控制（更新目标轮速）→ 速度环（消费
	新目标并写 PWM）→ 遥测（读速度缓存）→ OLED。PS2 读取是阻塞的软件 SPI，
	因此放在 50ms 慢环；OLED 最慢且最不关键，放最后避免拖累控制。

	为什么不用 time.NewTicker：TinyGo 的 time 实现连带 tzdata/reflect/sync，
	约 28KB Flash，Blue Pill 仅 64KB；DWT 零分配且精度更高。DWT 不可用时
	绝不构造 period=0 的 Ticker（会热循环），直接进入 failSafe；运行中
	Tick 连续失败 1000 次（约 1s）判定 DWT 停摆，同样进入 failSafe。
*/
func main() {
	// 延时 1s 让电源、PS2 接收器与 I2C 总线稳定。
	time.Sleep(time.Second)
	a := &app{cfg: defaultConfig, dist: -1}
	a.setup()
	// UART 解析在独立 goroutine 只做组帧，命令交主循环执行。
	go a.uartReceiver()

	// 说明见上方“主循环调度”；DWT 不可用时不构造 Ticker，直接失效保护。
	if !a.dwtOK {
		a.failSafe("DWT FAIL")
	}
	ticker := dwt.NewTicker(10_000)
	tick := 0
	misses := 0
	for {
		// Tick 非阻塞；未到点睡 1ms 再查。连续 1000 次（约 1s）失败说明
		// CYCCNT 停止递增，进入不可恢复的失效保护循环。
		if !ticker.Tick() {
			misses++
			if misses > 1000 {
				a.failSafe("DWT STALL")
			}
			time.Sleep(time.Millisecond)
			continue
		}
		misses = 0
		now := time.Now()
		tick++
		// 先执行上位机命令，保证 Stop/SetMode 本周期生效。
		a.handleUART(now)
		// 50ms 慢环：PS2 软件 SPI 会阻塞数毫秒；距离与手柄先于控制更新。
		if tick%5 == 0 {
			a.pollPS2()
			if r := a.sonar.Read(); r.Valid {
				a.dist = r.DistanceMM
				a.lastDistTick = tick
			}
			a.sonar.Trigger()
		}
		// 超过 150ms 无新距离视为无效，遥测编码为 0xFFFF。
		if tick-a.lastDistTick > 15 {
			a.dist = -1
		}
		// 20ms 控制环：按模式算出油门/转向并混控成左右轮目标百分比。
		if tick%2 == 0 {
			a.control(now)
		}
		// 50ms 速度环：读编码器、跑增量 PID、写 TB6612。
		if tick%5 == 0 {
			a.speedTick()
		}
		// 遥测在速度环之后，读到的是本周期的实际速度缓存。
		if tick%a.telemetryDiv == 0 {
			a.sendTelemetry()
		}
		// OLED 整屏刷新最慢（I2C 约 20ms），250ms 一次且优先级最低。
		if tick%25 == 0 {
			a.draw()
		}
	}
}

func (a *app) setup() {
	// 释放 PA15/PB3/PB4（JTAG 复用脚）供五路循迹使用。
	tool.DisableJTAG()

	// UART 最先配置以便输出初始化信息；LED 高=未连接/初始化中。
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	// DWT 是超声计时、PS2 位时序和 10ms 调度器的基础，必须尽早启用。
	a.dwtOK = dwt.Enable()

	// 先解除 I2C 总线死锁（从机可能拉低 SDA），再配置 400kHz。
	oled.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	// PCA9685：50Hz 周期，通道 1 为超声波云台，其余通道留作扩展。
	a.servos = pca9685.New(i2c, 0x40)
	a.servos.Configure(pca9685.PWMConfig{Period: a.cfg.PeriodNs})

	// OLED 先显示初始化提示，便于现场判断卡在哪个阶段。
	a.oled = oled.NewSSD1306(i2c, 0x3C)
	a.oled.ShowLine(0, "System Init...")
	a.oled.Display()

	// 电机驱动初始化后立即 Stop，确保上电到首次控制之间不会窜车。
	a.driver = motor.NewTB6612(motor.TB6612Config{
		PWM:      machine.TIM4,
		PWMA:     PWMA,
		PWMB:     PWMB,
		AIN1:     AIN1,
		AIN2:     AIN2,
		BIN1:     BIN1,
		BIN2:     BIN2,
		STBY:     a.cfg.STBY,
		HasSTBY:  a.cfg.HasSTBY,
		PeriodNs: a.cfg.MotorPeriodNs,
	})
	a.driver.Stop()

	// 左轮 TIM3、右轮 TIM2 硬件正交编码器；速度控制器负责闭环与堵转保护。
	a.encL = encoder.NewHardwareEncoder(3, EncLA, EncLB)
	a.encR = encoder.NewHardwareEncoder(2, EncRA, EncRB)
	a.speed = car.NewSpeedController(a.cfg.Speed)

	// 超声波注册后先触发一次，尽快得到首个有效距离。
	a.sonar = sonar.NewHCSR04(trig, echo)
	a.sonar.Trigger()

	// 循迹与循迹 PID（系数内部放大 1000 倍），设置积分限幅防饱和。
	a.tracker = tracking.NewDigital(tracking1, tracking2, tracking3, tracking4, tracking5)
	a.trackerPID = pid.New(a.cfg.Tracker.PID.Kp, a.cfg.Tracker.PID.Ki, a.cfg.Tracker.PID.Kd)
	a.trackerPID.SetMaxIntegral(a.cfg.Tracker.PID.MaxIntegral)

	// PS2 握手失败只提示，不影响 UART/Link 控制。
	a.ps2 = gamepad.NewPS2(clk, sel, cmd, dat)
	a.initPS2()

	// 安全默认状态：Manual、未使能、遥测 100ms、云台回中。
	a.mode = car.ModeManual
	a.uartCmd = make(chan protocol.Packet, 4)
	a.telemetryDiv = 10
	a.setServoAngle(a.cfg.UltrasonicChannel, 90)
}

// initPS2 在启动阶段握手并切换到红灯（类比）模式，最多重试 6 次（约 3s）。
// 失败不阻止启动：UART/Link 仍可控制，只是 Manual 模式不可用。
func (a *app) initPS2() {
	for i := 0; i < 6; i++ {
		if a.ps2.Config(false, true) {
			return
		}
		time.Sleep(500 * time.Millisecond)
	}
	if a.oled != nil {
		a.oled.ShowLine(1, "No PS2")
		a.oled.Display()
	}
}

/*
pollPS2 以 50ms 周期读取手柄并处理按键（读失败时只做失联处理）。

按键映射：

	L1       切换 Manual
	L2       切换 Tracker（复位循迹 PID）
	START    切换 ready 使能
	SELECT   紧急停止：ready=false、清油门/转向、清 Link
	Triangle/Cross  档位 level ±LevelStep，夹紧在 0..MaxLevel
	R1/R2    档位归零（按住即停车）

摇杆：右摇杆 Y 前后（取反后前进为正）、左摇杆 X 转向。
本车无 Auto 模式，因而没有 Square 键处理。

失联语义：conn=false、清空摇杆缓存、LED 拉高；非 Link 模式下若配置了
StopOnLinkLoss（或当前是 Manual）立即撤销 ready，避免断线后车辆继续跑。
Link 模式由 UART 保活，不因 PS2 掉线而退出。
*/
func (a *app) pollPS2() {
	if !a.ps2.Read() {
		a.conn = false
		// 失联时清空摇杆缓存，避免重新使能后按旧值驱动。
		a.stickX = 0
		a.stickY = 0
		led.High()
		if a.mode != car.ModeLink && (a.cfg.StopOnLinkLoss || a.mode == car.ModeManual) {
			a.ready = false
		}
		return
	}

	a.conn = true
	led.Low()

	// 模式切换：Tracker 进入时复位 PID，防止旧积分/历史误差残留。
	if a.ps2.ButtonPressed(gamepad.BtnL1) {
		a.mode = car.ModeManual
	}
	if a.ps2.ButtonPressed(gamepad.BtnL2) {
		a.mode = car.ModeTracker
		a.trackerPID.Reset()
	}
	// START 是人工使能开关：切换 ready，由 DriveAllowed 统一门控输出。
	if a.ps2.ButtonPressed(gamepad.BtnStart) {
		a.ready = !a.ready
	}
	// SELECT 紧急停止：撤销使能并清理 Link 旧目标。
	if a.ps2.ButtonPressed(gamepad.BtnSelect) {
		a.ready = false
		a.throttle = 0
		a.turn = 0
		a.clearLink()
	}
	// 档位调节：level 只影响模式输出层的速度缩放，不是 PWM。
	if a.ps2.ButtonPressed(gamepad.BtnTriangle) {
		a.level += a.cfg.LevelStep
		if a.level > a.cfg.MaxLevel {
			a.level = a.cfg.MaxLevel
		}
	}
	if a.ps2.ButtonPressed(gamepad.BtnCross) {
		a.level -= a.cfg.LevelStep
		if a.level < 0 {
			a.level = 0
		}
	}
	if a.ps2.Button(gamepad.BtnR1) || a.ps2.Button(gamepad.BtnR2) {
		a.level = 0
	}

	// Stick 已做中位死区并归一化；RY 向上为负，取反使前进为正。
	a.stickY = -a.ps2.Stick(gamepad.AxisRY)
	a.stickX = a.ps2.Stick(gamepad.AxisLX)
}

/*
speedTick 每 50ms 执行一次闭环速度更新，是唯一写 TB6612 PWM 的地方。

流程：
 1. 未使能（ready=false）：目标/实际/输出全清零，直接停车；
 2. 使能：每轮只调用一次 enc.Get() 读取“自上次读取以来的增量脉冲”，
    交给 car.SpeedController.Update；
 3. SpeedController 内部做编码器符号修正、增量式 PID（系数放大 1000）、
    PWM 限幅、MinPWM 死区补偿、每周期 SlewLimit 斜坡与堵转检测；
 4. 返回的 PWM 百分比写 TB6612，并缓存 speedL/R 供遥测/OLED 读取；
 5. 堵转锁定（PWM≥StallPWM 但连续 StallCycles 周期脉冲过小）时撤销
    ready 并清零目标，必须人工重新使能。

为什么遥测不能调用 enc.Get()：Get() 返回相对上次调用的增量并更新内部
lastCount；若遥测再读一次，会把属于速度环的脉冲“偷走”，导致 PID 少算
甚至误判堵转。所以遥测只读 speed.Speeds() 缓存（由本函数 Update 刷新）。
*/
func (a *app) speedTick() {
	if !a.ready {
		a.speed.SetTarget(0, 0)
		a.speed.Update(0, 0)
		a.driver.SetSpeed(0, 0)
		return
	}
	pwmL, pwmR := a.speed.Update(a.encL.Get(), a.encR.Get())
	a.driver.SetSpeed(pwmL, pwmR)
	if a.speed.Locked() {
		a.ready = false
		a.throttle = 0
		a.turn = 0
	}
}

// stop 立即清零目标与 PWM；不改变模式/ready，状态清理由调用方负责。
func (a *app) stop() {
	a.speed.SetTarget(0, 0)
	a.driver.SetSpeed(0, 0)
}

/*
control 是 20ms 控制环：先做统一安全门控，再按模式计算油门/转向，
最后用 ArcadeMix 混控成左右轮目标百分比。

DriveAllowed 规则（见 pkg/car/control.go）：

	ready=false            一律禁止；
	Link                   允许（UART 保活，不依赖 PS2）；
	Manual                 必须 conn=true；
	Tracker 且 StopOnLinkLoss=true  也必须 conn=true。

禁止时清零输出并 stop()，不进入模式逻辑。

模式：

	Manual   摇杆 × level；红外避障参数保留但本车无红外，obstacle 固定 false。
	Tracker  五路循迹误差经 PID 得到转向，油门固定为 level。
	Link     上位机 SetDrive/SetWheel 下发；500ms 无续期则回 Manual、
	         撤销 ready、输出清零。
	default  未知模式按 Manual 兜底并撤销 ready。

本车无 Auto 模式。控制层不写 PWM，只 SetTarget 目标轮速；
ArcadeMix 为 左=throttle+turn、右=throttle-turn（差速转向）。
*/
func (a *app) control(now time.Time) {
	if !car.DriveAllowed(a.ready, a.conn, a.mode, a.cfg.StopOnLinkLoss) {
		a.throttle = 0
		a.turn = 0
		a.stop()
		return
	}

	switch a.mode {
	case car.ModeManual:
		a.throttle, a.turn = car.ManualOutput(a.stickY, a.stickX, false, car.ManualConfig{
			Level:               a.level,
			SteeringGainPct:     a.cfg.SteeringGainPct,
			ObstacleThrottleCap: a.cfg.ManualObstacleThrottleCap,
		})
	case car.ModeTracker:
		a.trkErr = a.tracker.Read().Error
		a.throttle, a.turn = car.TrackerOutput(a.trkErr, a.level, a.trackerPID, a.cfg.Tracker)
	case car.ModeLink:
		// Link 保活只由 SetMode(3)/SetDrive/SetWheel 续期；Ping/Status 不算。
		if car.LinkExpired(now, a.lastLink, a.cfg.LinkTimeout) {
			a.mode = car.ModeManual
			a.ready = false
			a.throttle = 0
			a.turn = 0
		} else {
			a.throttle, a.turn = car.LinkOutput(a.linkThrottle, a.linkTurn)
		}
	default:
		a.mode = car.ModeManual
		a.ready = false
		a.throttle = 0
		a.turn = 0
	}

	// Link 超时或未知模式可能在 switch 内撤销 ready，这里再兜底一次。
	if !a.ready {
		a.stop()
		return
	}
	left, right := car.ArcadeMix(a.throttle, a.turn)
	a.speed.SetTarget(left, right)
}

// clearLink 清空 Link 目标并把最后指令时间置零（零值视为已过期）。
func (a *app) clearLink() {
	a.linkThrottle = 0
	a.linkTurn = 0
	a.lastLink = time.Time{}
}

/*
sendTelemetry 以 telemetryDiv×10ms 的周期发一帧 EVT/System/Telemetry。

16 字节载荷布局（大端）：

	0     u8  mode         0 Manual / 1 Tracker / 3 Link（本车无 2 Auto）
	1     u8  flags        Ready/PS2/Link/LineActive
	2     i8  throttle     -100..100
	3     i8  turn         -100..100
	4-5   u16 distance_mm  有效距离毫米；无样本/过期固定 0xFFFF
	6-7   u16 ir_mask      本车无红外，固定 0
	8-9   u16 tracker_mask bit0..bit4 五路循迹（低电平=压线=1）
	10-11 i16 yaw_centi    本车无 IMU，固定 0
	12-13 i16 speed_l      左轮实际速度（脉冲/50ms，速度环缓存）
	14-15 i16 speed_r      右轮实际速度

速度必须来自缓存：encoder.Get() 会消费增量并更新 lastCount，在遥测里
再读会抢走 PID 的脉冲，造成测速失真或误判堵转。
*/
func (a *app) sendTelemetry() {
	a.telemetrySeq++
	l, r := a.speed.Speeds()
	a.speedL = int16(l)
	a.speedR = int16(r)

	t := a.currentTelemetry()
	p := protocol.NewTelemetryPacket(a.telemetrySeq, t)
	var buf [protocol.MaxFrameLen]byte
	if n := p.Encode(buf[:]); n > 0 {
		uart.Write(buf[:n])
	}
}

// currentTelemetry 汇总状态为 16 字节 Telemetry，供周期上报与 System.Status。
// flags：Ready（允许驱动）、PS2（手柄在线）、Link（Link 模式）、
// LineActive（任一循迹压线）。本车没有红外/IMU/避障，IRMask/YawCentiDeg
// 固定 0，也不会置 Avoiding/Obstacle/IMU 位。
// 距离无效（-1/过期/超范围）统一编码为 0xFFFF。
func (a *app) currentTelemetry() protocol.Telemetry {
	flags := uint8(0)
	if a.ready {
		flags |= protocol.FlagReady
	}
	if a.conn {
		flags |= protocol.FlagPS2
	}
	if a.mode == car.ModeLink {
		flags |= protocol.FlagLink
	}
	trackerMask := a.tracker.Read().Mask
	if trackerMask != 0 {
		flags |= protocol.FlagLineActive
	}

	dist := uint16(protocol.InvalidDistance)
	if a.dist >= 0 && a.dist <= 65534 {
		dist = uint16(a.dist)
	}

	return protocol.Telemetry{
		Mode:        uint8(a.mode),
		Flags:       flags,
		Throttle:    int8(a.throttle),
		Turn:        int8(a.turn),
		DistanceMM:  dist,
		IRMask:      0,
		TrackerMask: trackerMask,
		YawCentiDeg: 0,
		SpeedL:      a.speedL,
		SpeedR:      a.speedR,
	}
}

/*
draw 每 250ms 刷一屏调试信息。

OLED 为 128×64，按 8 像素分 8 行（row 0..7）；Proggy 小字体约 6px 宽，
每行约 21 个字符。ShowLine 对 row<0 或 row>7 直接丢弃（行裁剪），
超长文本自然裁掉右边界、不换行。本车用 0..6 行，第 7 行保留：

	0 Arcade M:模式        1 Conn:PS2 在线 Rdy:使能
	2 Dist:距离(mm)        3 Thr/Turn:控制输出
	4 Lvl:档位             5 Err:循迹误差
	6 T:五路循迹原始电平
*/
func (a *app) draw() {
	a.oled.Clear()
	a.oled.ShowLine(0, "Arcade M:"+tool.Itoa(int(a.mode)))
	a.oled.ShowLine(1, "Conn:"+tool.BoolStr(a.conn)+" Rdy:"+tool.BoolStr(a.ready))
	a.oled.ShowLine(2, "Dist:"+tool.Itoa(int(a.dist)))
	a.oled.ShowLine(3, "Thr:"+tool.Itoa(int(a.throttle))+" Turn:"+tool.Itoa(int(a.turn)))
	a.oled.ShowLine(4, "Lvl:"+tool.Itoa(int(a.level)))
	a.oled.ShowLine(5, "Err:"+tool.Itoa(int(a.trkErr)))
	a.oled.ShowLine(6, "T:"+tracking.PinState(a.tracker.Read().Pins))
	a.oled.Display()
}

// failSafe 进入最小失效保护循环：DWT 不可用或停摆后不再读取 PS2、
// 不再触发声呐、不再执行控制，只保持 UART 可达并周期上报无效距离。
// 先撤销使能、清 Link、停车并置 dist=-1（遥测编码为 0xFFFF）；
// 该函数不返回，恢复正常运行只能通过复位。
func (a *app) failSafe(msg string) {
	a.ready = false
	a.conn = false
	a.throttle = 0
	a.turn = 0
	a.dist = -1
	a.clearLink()
	a.stop()

	uart.Write([]byte("[STM32] " + msg + "\r\n"))
	if a.oled != nil {
		a.oled.Clear()
		a.oled.ShowLine(0, "Arcade")
		a.oled.ShowLine(1, msg)
		a.oled.Display()
	}

	// 不依赖 DWT，用固定 10ms 睡眠维持节拍；只服务 UART 与遥测。
	tick := 0
	for {
		tick++
		a.handleUARTFailSafe()
		if tick%a.telemetryDiv == 0 {
			a.sendTelemetry()
		}
		time.Sleep(10 * time.Millisecond)
	}
}

// handleUARTFailSafe 只处理 Ping/Status/Stop/SetTelemetry；其余命令回 NotReady。
func (a *app) handleUARTFailSafe() {
	for {
		select {
		case p := <-a.uartCmd:
			a.executeFailSafe(p)
		default:
			return
		}
	}
}

// executeFailSafe 是失效保护下的极简命令集：System.Ping/Status/Stop/
// SetTelemetry 与 Chassis.Stop 可用，其余（含驱动、舵机、模式切换）
// 一律回 NotReady；不执行任何控制或舵机动作。
func (a *app) executeFailSafe(p protocol.Packet) {
	switch p.Dev {
	case protocol.DevSystem:
		switch p.Cmd {
		case protocol.CmdSystemPing:
			a.sendResponse(p, protocol.ResultOK, nil)
		case protocol.CmdSystemStatus:
			t := a.currentTelemetry()
			pl := t.Payload()
			a.sendResponse(p, protocol.ResultOK, pl[:])
		case protocol.CmdSystemStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
			a.stop()
			a.sendResponse(p, protocol.ResultOK, nil)
		case protocol.CmdSystemSetTelemetry:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ms := int(binary.BigEndian.Uint16(p.Payload[0:2]))
			div := ms / 10
			if div < 1 {
				div = 1
			}
			if div > 100 {
				div = 100
			}
			a.telemetryDiv = div
			a.sendResponse(p, protocol.ResultOK, nil)
		default:
			a.sendResponse(p, protocol.ResultNotReady, nil)
		}
	case protocol.DevChassis:
		if p.Cmd == protocol.CmdChassisStop {
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
			a.stop()
			a.sendResponse(p, protocol.ResultOK, nil)
			return
		}
		a.sendResponse(p, protocol.ResultNotReady, nil)
	default:
		a.sendResponse(p, protocol.ResultNotReady, nil)
	}
}

/*
uartReceiver 独占 UART1 接收侧：逐字节喂给 protocol.Parser（帧状态机），
只有同步头/版本/长度/CRC/尾字节全部校验通过才产生 Packet。解析成功后
非阻塞写入深度 4 的 uartCmd；队列满丢弃当前帧（命令通常重发，宁可丢帧
也不阻塞接收或主循环）。该 goroutine 只组帧，不读写应用状态；命令执行
全部在主循环，天然避免锁与竞态。
*/
func (a *app) uartReceiver() {
	parser := protocol.NewParser()
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				time.Sleep(time.Millisecond)
				continue
			}
			if p, ok := parser.Feed(b); ok {
				select {
				case a.uartCmd <- p:
				default:
				}
			}
		} else {
			time.Sleep(time.Millisecond)
		}
	}
}

// handleUART 在主循环每个 10ms 节拍开头排空命令队列，保证 Stop 等安全
// 相关命令尽早生效。
func (a *app) handleUART(now time.Time) {
	for {
		select {
		case p := <-a.uartCmd:
			a.execute(p, now)
		default:
			return
		}
	}
}

/*
execute 是协议命令分发器，运行在主循环上下文（单线程，无并发）。

分发结构：

	DevSystem    Stop/Ping/Status/SetMode/SetTelemetry/SetReady/Reset
	DevChassis   Stop/SetDrive/SetWheel/SetPID/SetLevel/SetSpeedPID/
	             SetClosedLoop/SetMaxPulses
	DevSteering  SetAngle/SetPulse/Center（通道 0..15）
	DevSonar     Read/SetServoAngle
	DevTracker   Read（i16 err + u16 mask）
	DevIMU       不支持（本车无 MPU），落入 default 回 BadCmd

带载荷命令先检查 p.Len 再按大端解析，长度不足返回 BadArg；未知设备/
命令返回 BadCmd；SetDrive/SetWheel 仅在 Link 模式可用（并作为保活续期），
其它模式返回 NotReady。普通命令处理成功后在函数末尾统一回 OK；
Status/Read 类命令提前返回带载荷的 OK。
本车模式只有 0 Manual / 1 Tracker / 3 Link，SetMode(2)（Auto）返回 BadArg。
*/
func (a *app) execute(p protocol.Packet, now time.Time) {
	switch p.Dev {
	case protocol.DevSystem:
		// 系统组：Stop 撤销使能；Ping 仅回 OK；Status 返回 16 字节遥测；
		// SetMode 切模式并复位对应状态；SetTelemetry 调节周期；
		// SetReady 直接设置使能；Reset 回到上电安全状态。
		switch p.Cmd {
		case protocol.CmdSystemStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
		case protocol.CmdSystemPing:
			// 空操作，末尾统一回 ResultOK。
		case protocol.CmdSystemStatus:
			t := a.currentTelemetry()
			pl := t.Payload()
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSystemSetMode:
			// 仅支持 0 Manual / 1 Tracker / 3 Link；2(Auto) 与其它值回 BadArg。
			// 进入 Link 即视为上位机接管并使能，lastLink 立即续期。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			switch car.Mode(p.Payload[0]) {
			case car.ModeManual:
				a.mode = car.ModeManual
			case car.ModeTracker:
				a.mode = car.ModeTracker
				a.trackerPID.Reset()
			case car.ModeLink:
				a.mode = car.ModeLink
				a.ready = true
				a.lastLink = now
				a.linkThrottle = 0
				a.linkTurn = 0
			default:
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
		case protocol.CmdSystemSetTelemetry:
			// 载荷为毫秒，按 10ms 节拍量化并夹紧到 10..1000ms。
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			div := int(binary.BigEndian.Uint16(p.Payload[0:2])) / 10
			if div < 1 {
				div = 1
			}
			if div > 100 {
				div = 100
			}
			a.telemetryDiv = div
		case protocol.CmdSystemSetReady:
			// 直接设置使能位；只影响 DriveAllowed，不改变当前模式。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.ready = p.Payload[0] != 0
		case protocol.CmdSystemReset:
			// 回到上电安全状态：Manual、未使能、停车并清空 Link 目标。
			a.ready = false
			a.mode = car.ModeManual
			a.throttle = 0
			a.turn = 0
			a.linkThrottle = 0
			a.linkTurn = 0
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevChassis:
		// 底盘组：Stop 任意模式可用；SetDrive/SetWheel 只允许 Link
		// （作为保活续期）；PID/level/速度环参数命令任意模式可用。
		switch p.Cmd {
		case protocol.CmdChassisStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
		case protocol.CmdChassisSetDrive:
			// 直接给油门/转向（i8），是 Link 的主要控制与续期命令。
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			a.linkThrottle = int16(int8(p.Payload[0]))
			a.linkTurn = int16(int8(p.Payload[1]))
			a.lastLink = now
		case protocol.CmdChassisSetWheel:
			// 左右轮百分比，反解为油门/转向后走统一的差速混控。
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			left := int16(int8(p.Payload[0]))
			right := int16(int8(p.Payload[1]))
			a.linkThrottle, a.linkTurn = car.WheelToArcade(left, right)
			a.lastLink = now
		case protocol.CmdChassisSetPID:
			// 循迹 PID 系数（i16，内部放大 1000 倍），写入后 Reset 防旧状态污染。
			if p.Len < 6 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.trackerPID.Kp = int32(int16(binary.BigEndian.Uint16(p.Payload[0:2])))
			a.trackerPID.Ki = int32(int16(binary.BigEndian.Uint16(p.Payload[2:4])))
			a.trackerPID.Kd = int32(int16(binary.BigEndian.Uint16(p.Payload[4:6])))
			a.trackerPID.Reset()
		case protocol.CmdChassisSetLevel:
			// 档位为 u8，夹紧到 0..MaxLevel（默认 90，留安全余量）。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			lvl := int16(p.Payload[0])
			if lvl < 0 {
				lvl = 0
			}
			if lvl > a.cfg.MaxLevel {
				lvl = a.cfg.MaxLevel
			}
			a.level = lvl
		case protocol.CmdChassisSetSpeedPID:
			// 速度环增量 PID 系数（非负 i16 放大 1000）；SetPID 会复位
			// 两轮 PID/堵转计数并解锁。
			if p.Len < 6 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			kp := int32(int16(binary.BigEndian.Uint16(p.Payload[0:2])))
			ki := int32(int16(binary.BigEndian.Uint16(p.Payload[2:4])))
			kd := int32(int16(binary.BigEndian.Uint16(p.Payload[4:6])))
			if kp < 0 || ki < 0 || kd < 0 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.speed.SetPID(kp, ki, kd)
			a.cfg.Speed.Kp, a.cfg.Speed.Ki, a.cfg.Speed.Kd = kp, ki, kd
		case protocol.CmdChassisSetClosedLoop:
			// 关闭闭环后直接按目标百分比开环输出（仍含死区补偿）。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			enabled := p.Payload[0] != 0
			a.speed.SetEnabled(enabled)
			a.cfg.Speed.Enabled = enabled
		case protocol.CmdChassisSetMaxPulses:
			// 满速时 50ms 的编码器脉冲数，是速度环标尺；0 会让目标恒为 0，故拒绝。
			if p.Len < 4 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			left := int32(binary.BigEndian.Uint16(p.Payload[0:2]))
			right := int32(binary.BigEndian.Uint16(p.Payload[2:4]))
			if left == 0 || right == 0 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.speed.SetMaxPulses(left, right)
			a.cfg.Speed.MaxPulsesL, a.cfg.Speed.MaxPulsesR = left, right
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSteering:
		// 舵机组：通道号 0..15（PCA9685 共 16 路），越界返回 BadArg。
		// 本车没有前轮转向，所有通道统一使用 Servo 的 0.5–2.5ms 范围，
		// 通道 1 通常为超声波云台；直接写云台通道无需额外缓存处理。
		switch p.Cmd {
		case protocol.CmdSteeringSetAngle:
			// 角度 0..180°，由 ServoAnglePulse 线性映射到通道脉宽范围。
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ch := p.Payload[0]
			if ch > 15 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(ch, int(p.Payload[1]))
		case protocol.CmdSteeringSetPulse:
			// 载荷为微秒，固件乘 1000 转纳秒，再由 PulseToTick 夹紧到范围。
			if p.Len < 3 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ch := p.Payload[0]
			if ch > 15 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			pulseUs := int(binary.BigEndian.Uint16(p.Payload[1:3]))
			a.setServoPulse(ch, pulseUs*1000)
		case protocol.CmdSteeringCenter:
			// 中位统一 90°（约 1.5ms）。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			ch := p.Payload[0]
			if ch > 15 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(ch, 90)
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSonar:
		// 超声波组：Read 返回最近有效距离（毫米），无样本/过期回 0xFFFF；
		// SetServoAngle 只移动云台，周期 50ms 自动触发测量。
		switch p.Cmd {
		case protocol.CmdSonarRead:
			var pl [2]byte
			d := uint16(protocol.InvalidDistance)
			if a.dist >= 0 && a.dist <= 65534 {
				d = uint16(a.dist)
			}
			binary.BigEndian.PutUint16(pl[:], d)
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSonarSetServoAngle:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(a.cfg.UltrasonicChannel, int(p.Payload[0]))
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevTracker:
		// 循迹组：返回 i16 误差（约 -200..200）与 u16 五路位掩码。
		if p.Cmd != protocol.CmdTrackerRead {
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}
		var pl [4]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(int16(a.trkErr)))
		binary.BigEndian.PutUint16(pl[2:4], a.tracker.Read().Mask)
		a.sendResponse(p, protocol.ResultOK, pl[:])
		return

	default:
		// 含 DevIMU：本车无 MPU，按未知设备返回 BadCmd。
		a.sendResponse(p, protocol.ResultBadCmd, nil)
		return
	}

	a.sendResponse(p, protocol.ResultOK, nil)
}

// sendResponse 构造 RSP 帧：载荷首字节固定为结果码，其后可选响应数据
// （Status 的 16 字节遥测、Sonar 的 2 字节距离等）。Dev/Cmd/Seq 原样回显，
// 主机据此匹配请求与响应。使用栈上缓冲，无堆分配。
func (a *app) sendResponse(req protocol.Packet, result uint8, payload []byte) {
	var data [protocol.MaxPayload]byte
	data[0] = result
	n := 1
	if len(payload) > 0 {
		n += copy(data[1:], payload)
	}
	resp := protocol.NewPacket(protocol.TypeRsp, req.Dev, req.Cmd, req.Seq, data[:n])
	var buf [protocol.MaxFrameLen]byte
	if size := resp.Encode(buf[:]); size > 0 {
		uart.Write(buf[:size])
	}
}

// setServoPulse 写单通道脉宽（ns），PulseToTick 负责范围夹紧与反向安装
// （Min>Max）归一化；本车所有通道共用 Servo 配置。
func (a *app) setServoPulse(ch uint8, pulseNs int) {
	a.servos.SetPhased(ch, 0, car.PulseToTick(pulseNs, a.cfg.Servo))
}

// setServoAngle 把 0..180° 角度换算为脉宽后写入指定通道。
func (a *app) setServoAngle(ch uint8, angle int) {
	a.setServoPulse(ch, car.ServoAnglePulse(angle, a.cfg.Servo))
}
