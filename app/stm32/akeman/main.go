package main

/*
AkeMan（阿克曼转向）整车固件设计说明

一、硬件拓扑
  MCU：STM32F103C8T6（Blue Pill，72MHz），TinyGo target=bluepill。
  动力：TB6612FNG 双 H 桥。TIM4 CH3/CH4 输出 20kHz PWM（PB8/PB9），
        PB15/PB14、PB13/PB12 分别为左/右电机方向（反相驱动）。
  转向：前轮转向舵机接 PCA9685 通道 0；后轮由 TB6612 差速驱动，二者
        组合成阿克曼底盘（前轮打角，后轮差速补偿转弯半径）。
  云台：超声波 HC-SR04 固定在 PCA9685 通道 1 的舵机上，可 0–180° 扫描。
  姿态：MPU6050 经 I2C1 接入，垂直安装，使用 Y 轴角速度积分得到偏航角。
  人机：PS2 手柄（软件 SPI）、SSD1306 OLED（I2C）、UART1（115200 8N1）。
  传感：5 路循迹（低有效）、左右红外（上拉、低有效、中断）、超声波。
  反馈：左右轮增量式正交编码器（TIM3/TIM2 硬件编码器模式，4 倍频）。

二、引脚语义（对应下方 var 块）
  PWMA/PWMB       PB8/PB9         TIM4 CH3/CH4，左/右电机 PWM，20kHz
  AIN1/AIN2       PB15/PB14       左电机方向（一高一低决定正反转）
  BIN1/BIN2       PB13/PB12       右电机方向
  EncLA/EncLB     PA6/PA7         左编码器 A/B（TIM3 CH1/CH2）
  EncRA/EncRB     PA1/PA0         右编码器 A/B（TIM2 CH2/CH1）
  trig/echo       PB10/PB11       超声波触发/回响（Echo 下降沿由 DWT 计时）
  irLeft/irRight  PC15/PB1        左/右红外，低有效，GPIO 中断更新位掩码
  clk/sel/cmd/dat PA5/PA4/PA3/PA2 PS2 软件 SPI（SEL 即片选/ATT）
  tracking1..5    PA15/PB3/PB4/PB5/PC1 循迹 1–5，低电平=压线
  注意：PA15/PB3/PB4 默认是 JTAG 引脚，必须先 DisableJTAG() 才能当 GPIO；
        PC13–PC15 非 5V 容忍，PS2 接收器与红外模块必须用 3.3V 供电。

三、初始化顺序（setup）
  1. 上电延时 1s：等待电源、手柄接收器与总线稳定，避开冷启动时钟切换。
  2. 关 JTAG、配置 UART/LED，并尽早启用 DWT（超声、PS2 时序与 10ms 节拍都依赖它）。
  3. I2C 死锁恢复后配置 400kHz；MPU6050 先设偏航轴，再留 2s 静止完成零偏校准
     （校准期间车辆必须完全静止，否则后续偏航角会持续漂移）。
  4. TB6612 初始化后立刻 Stop()，确保上电不会因方向引脚悬空而窜车。
  5. 编码器与速度控制器；PCA9685 舵机；OLED；超声波注册并触发首测。
  6. 传感器中枢注册红外中断、循迹、PS2（最多 6 次握手，失败只提示不阻塞）。
  7. 最后写入安全默认值：Manual 模式、ready=false、舵机回中、遥测 100ms。

四、安全模型（详见 control / speedTick / failSafe）
  - 上电默认 ready=false；任何驱动输出都必须先通过 car.DriveAllowed 门控：
    ready 必须为 true；Manual 必须连着 PS2；Tracker/Auto 在 StopOnLinkLoss=true
    时也必须连着 PS2；Link 不依赖 PS2，但必须每 500ms 收到新指令。
  - SELECT、System.Stop、Chassis.Stop、Reset 都会置 ready=false、清零油门/转向、
    clearLink，控制/速度环在下一节拍（≤50ms）停车；恢复只能由用户重新按
    START 或上位机 SetReady。
  - PS2 掉线会清空摇杆缓存并（视配置）撤销 ready，防止恢复连接后按旧值猛冲。
  - 速度环检测到堵转后锁存 locked 并撤销 ready；PWM 归零，必须人工重新使能。
  - DWT 不可用或计数停摆（连续 1000 次 Tick 失败）进入 failSafe 最小循环：
    不读 PS2、不测距、不控制，只保留 UART 响应与遥测，直至复位。
  - 控制层只产生“油门/转向”或目标轮速百分比，绝不直接写 PWM；
    真正的 PWM 只由 50ms 速度环写 TB6612，便于统一限幅、斜坡与堵转保护。
*/

import (
	"encoding/binary"
	"time"

	"github.com/zombie-k/tinygo/drivers/gamepad"
	"github.com/zombie-k/tinygo/drivers/imu"
	"github.com/zombie-k/tinygo/drivers/motor"
	"github.com/zombie-k/tinygo/drivers/oled"
	"github.com/zombie-k/tinygo/drivers/sonar"
	"github.com/zombie-k/tinygo/drivers/tracking"
	"github.com/zombie-k/tinygo/pkg/car"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/tool"
	"machine"
	"tinygo.org/x/drivers/pca9685"
)

const (
	bitIRLeft  uint8 = 0
	bitIRRight uint8 = 1
)

var (
	// 板载外设：UART1 与上位机通信；LED 指示 PS2 连接状态；
	// I2C1 挂 OLED(0x3C)、PCA9685(0x40)、MPU6050(0x68)。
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

	// 红外避障：上拉输入、低有效，GPIO 中断直接把状态写入 SensorHub 位掩码。
	irLeft  = machine.PC15
	irRight = machine.PB1

	// PS2 手柄软件 SPI：clk 时钟、sel 片选、cmd 主机输出、dat 从机输入。
	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2

	// 五路循迹：上拉输入，低电平表示压线；PA15/PB3/PB4 需先关闭 JTAG。
	// 注意 arcade 的第 5 路是 PC14，两车接线不同，不能直接互换固件。
	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC1
)

type app struct {
	// cfg 为编译期默认参数；部分参数可在运行时经协议覆盖（PID/level 等），
	// 覆盖时同步写回 cfg 以便当前开机周期内保持一致。
	cfg Config

	// 外设与算法对象。
	driver     motor.Driver
	oled       oled.Screen
	servos     pca9685.Dev
	hub        *device.SensorHub
	encL       *encoder.HardwareEncoder
	encR       *encoder.HardwareEncoder
	speed      *car.SpeedController
	tracker    tracking.Sensor
	sonar      sonar.Sensor
	ps2        gamepad.Gamepad
	trackerPID *pid.Controller
	mpu        imu.Sensor
	avoider    *car.Avoider
	start      time.Time
	dwtOK      bool

	// 运行状态：mode 为当前模式；ready 是用户/上位机使能；conn 为 PS2 在线；
	// level 是 0..MaxLevel 的速度档位（不是 PWM）。
	mode  car.Mode
	ready bool
	conn  bool
	level int16

	// 20ms 控制周期的输入缓存：stickY 前后（前进为正）、stickX 转向、
	// sonarStick 手动控制超声波云台；摇杆取值均为 -90..90。
	stickX     int16
	stickY     int16
	sonarStick int16

	// 控制输出与传感器快照：throttle/turn 为 -100..100；trkErr 约 -200..200；
	// dist 单位毫米（-1 表示无有效样本）；yawCenti 单位 0.01°；
	// speedL/R 由 50ms 速度环写入，供遥测/OLED 读取（单位：脉冲/50ms）。
	throttle int16
	turn     int16
	trkErr   int32
	dist     int32
	distSeq  uint32
	yawCenti int32
	speedL   int16
	speedR   int16

	// 上一次写入的云台脉宽（-1 表示缓存失效）与最近有效距离所在的 tick。
	lastSonarPulse int
	lastDistTick   int

	// Link 模式状态：最近一次有效指令时间及最近下发的目标值。
	linkThrottle int16
	linkTurn     int16
	lastLink     time.Time

	// telemetryDiv 单位是 10ms 节拍数（默认 10 → 100ms）；uartCmd 是
	// 解析 goroutine 与主循环之间的有界队列。
	telemetrySeq uint8
	telemetryDiv int
	uartCmd      chan protocol.Packet
}

/*
主循环调度（软实时，10ms 基准节拍）

	节拍来源：dwt.NewTicker(10_000) 的单位是微秒，即 10ms；它比较 DWT CYCCNT
	硬件周期计数，读取只需一条指令、无内存分配、无 goroutine/timer 依赖。
	每个滴答用 tick%N 分频出各任务，tick 只用于分频；Link 超时、避障相位等
	到期判断一律使用 time.Now() 的真实时间，避免 tick 因阻塞或合帧漂移后
	时间语义失真。距离过期是例外：按 tick 计数（>15 个节拍）在每轮循环判断，
	主循环被阻塞时可能略滞后，但只影响数据新鲜度，不影响安全性。

	节拍分配：
	  tick%2  == 0   20ms   updateIMU + control        —— 姿态与控制决策
	  tick%5  == 0   50ms   pollPS2 + 超声 + speedTick —— 手柄、距离、速度环
	  tick%10 == 0  100ms   sendTelemetry（默认；SetTelemetry 可调 10–1000ms）
	  tick%25 == 0  250ms   draw                       —— OLED 刷新

	执行顺序：UART 命令 → 传感器/控制 → 速度环 → 遥测 → 显示。控制层先更新
	目标轮速，速度环在随后的 50ms 节拍消费最新目标（两者重合时同拍生效）；
	遥测放在速度环之后才能上报本周期的实际速度；OLED 最慢且最不关键，放最后，
	即使 I2C 阻塞也不拖累控制与速度环。

	为什么不用 time.NewTicker：TinyGo 的 time 实现会连带 tzdata/reflect/sync，
	实测约 28KB Flash，而 Blue Pill 只有 64KB；DWT 方案零堆分配且精度更高。
	DWT 不可用时绝不构造 period=0 的 Ticker（会变成热循环），而是直接进入
	failSafe 最小循环；运行中若 Tick 连续失败超过 1000 次（约 1s），判定 DWT
	停摆并同样进入 failSafe。正常等待期间每次失败 sleep 1ms，避免忙等耗电/发热。
*/
func main() {
	// 延时 1s 让电源、PS2 接收器与 I2C 总线稳定，也给下载器复位留出时间。
	time.Sleep(time.Second)
	a := &app{cfg: defaultConfig, dist: -1, lastSonarPulse: -1}
	a.setup()
	// UART 解析放在独立 goroutine，只做逐字节组帧，命令交给主循环执行。
	go a.uartReceiver()

	// 使用 DWT 周期计数器做 10ms 节拍，避免 time.NewTicker 引入
	// tzdata/reflect/sync 依赖（约 28KB Flash）。DWT 不可用时只构造
	// 最小失效保护循环，绝不构造处于禁用状态的 Ticker（period=0 会热循环）。
	if !a.dwtOK {
		a.failSafe("DWT FAIL")
	}
	ticker := dwt.NewTicker(10_000)
	tick := 0
	misses := 0
	for {
		// Tick 非阻塞：未到点返回 false，睡 1ms 再查询。连续 1000 次仍不到点
		// （约 1s）说明 CYCCNT 已停止递增，进入不可恢复的失效保护循环。
		if !ticker.Tick() {
			misses++
			if misses > 1000 {
				a.failSafe("DWT STALL")
			}
			time.Sleep(time.Millisecond)
			continue
		}
		misses = 0
		// 每个调度周期只取一次真实时间；tick 仅用于任务分频。
		now := time.Now()
		tick++
		// 先处理上位机命令，保证 Stop/SetMode 在本周期生效。
		a.handleUART(now)
		// 50ms 慢环：PS2 读取会阻塞数毫秒（软件 SPI），因此不能放在 20ms
		// 控制路径里；距离与手柄在控制之前更新，控制看到的是本周期新值。
		if tick%5 == 0 {
			a.pollPS2()
			// Read 只在新样本到达时 Valid=true；distSeq 用于避障状态机
			// 判断“扫描后是否已产生新测量”。
			if r := a.sonar.Read(); r.Valid {
				a.dist = r.DistanceMM
				a.distSeq++
				a.lastDistTick = tick
				a.hub.UpdateMeasures(r.DistanceMM, -1, -1, -1)
			}
			a.sonar.Trigger()
		}
		// 超过 150ms 无新距离视为无效，避免状态机与遥测使用陈旧数据。
		if tick-a.lastDistTick > 15 {
			a.dist = -1
		}
		// 20ms 控制环：先更新偏航角（避障/遥测使用），再根据模式计算
		// 新的油门/转向，并换算成左右轮目标百分比。
		if tick%2 == 0 {
			a.updateIMU()
			a.control(now)
		}
		// 50ms 速度环：读编码器、跑增量 PID、写 TB6612。
		if tick%5 == 0 {
			a.speedTick()
		}
		// 遥测放在速度环之后，speed.Speeds() 已是本周期的实际值；
		// telemetryDiv 默认 10（100ms），运行时可被协议改到 1..100。
		if tick%a.telemetryDiv == 0 {
			a.sendTelemetry()
		}
		// OLED 刷新最慢（整屏 I2C 约 20ms），250ms 一次且优先级最低。
		if tick%25 == 0 {
			a.draw()
		}
	}
}

func (a *app) setup() {
	// 释放 PA15/PB3/PB4（JTAG 复用脚）供五路循迹使用，也避免 SWD 占用干扰。
	tool.DisableJTAG()

	// UART 最先配置，保证后续初始化阶段的提示信息可被上位机看到；
	// LED 高电平表示“未连接/正在初始化”，PS2 连接成功后拉低。
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	// DWT 是超声计时、PS2 位时序和 10ms 调度器的基础，必须尽早启用。
	// 失败时 dwtOK=false，main 会直接进入 failSafe，不构造禁用状态的 Ticker。
	a.dwtOK = dwt.Enable()

	// 上电时从机可能因复位时序把 SDA 拉低造成总线死锁；先手动打 9 个时钟
	// 并发送 STOP 解除，再配置 400kHz。总线恢复后稍等从机完成上电自检。
	oled.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	time.Sleep(200 * time.Millisecond)

	// MPU6050：垂直安装，先指定积分轴/符号，再静止 2s 后采样 256 帧求陀螺零偏。
	// 校准期间车身必须完全静止；若方向装反，改 config 的 MPUYawSign 而不是控制符号。
	a.mpu = imu.NewMPU6050(i2c)
	a.mpu.SetYawAxis(a.cfg.MPUYawAxis, a.cfg.MPUYawSign)
	uart.Write([]byte("[STM32] MPU6050: calibrating, keep still...\r\n"))
	time.Sleep(2 * time.Second)
	a.mpu.Calibrate()

	// 电机驱动：初始化后立即 Stop，确保上电到首次控制之间不会窜车。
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
	// 左轮 TIM3、右轮 TIM2，硬件正交编码器模式（4 倍频）。
	a.encL = encoder.NewHardwareEncoder(3, EncLA, EncLB)
	a.encR = encoder.NewHardwareEncoder(2, EncRA, EncRB)
	a.speed = car.NewSpeedController(a.cfg.Speed)

	// PCA9685：50Hz 周期；通道 0 前轮转向、通道 1 超声波云台。
	a.servos = pca9685.New(i2c, 0x40)
	a.servos.Configure(pca9685.PWMConfig{Period: a.cfg.PeriodNs})

	// OLED 先显示初始化提示，便于现场判断卡在哪个阶段。
	a.oled = oled.NewSSD1306(i2c, 0x3C)
	a.oled.ShowLine(0, "System Init...")
	a.oled.Display()

	// 超声波注册后先触发一次，尽快得到首个有效距离。
	a.sonar = sonar.NewHCSR04(trig, echo)
	a.sonar.Trigger()

	// 红外接入 SensorHub：bit0 左、bit1 右，activeLow=1，使用 GPIO 中断
	// 自动维护原子位掩码，主循环读取时无需轮询引脚。
	a.hub = device.NewSensorHub()
	a.hub.RegisterDigital(irLeft, bitIRLeft, 1)
	a.hub.RegisterDigital(irRight, bitIRRight, 1)
	a.hub.EnableDigitalInterrupts()

	// 循迹与循迹 PID（系数内部放大 1000 倍），并设置积分限幅防止饱和。
	a.tracker = tracking.NewDigital(tracking1, tracking2, tracking3, tracking4, tracking5)
	a.trackerPID = pid.New(a.cfg.Tracker.PID.Kp, a.cfg.Tracker.PID.Ki, a.cfg.Tracker.PID.Kd)
	a.trackerPID.SetMaxIntegral(a.cfg.Tracker.PID.MaxIntegral)

	// PS2 与避障状态机；手柄握手失败只提示，不影响 UART/Link 控制。
	a.ps2 = gamepad.NewPS2(clk, sel, cmd, dat)
	a.avoider = car.NewAvoider(a.cfg.Avoid)
	a.initPS2()

	// 安全默认状态：手动模式、未使能、遥测 100ms；舵机回中避免上电打角。
	a.mode = car.ModeManual
	a.uartCmd = make(chan protocol.Packet, 4)
	a.telemetryDiv = 10
	a.start = time.Now()
	a.setServoAngle(a.cfg.UltrasonicChannel, 90)
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(0, a.cfg.TurnServo))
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

	L1       切换 Manual（并复位避障状态机）
	L2       切换 Tracker（复位循迹 PID 与避障）
	Square   切换 Auto（仅 akeman；复位避障）
	START    切换 ready 使能；在 Auto 下使能时复位避障，从 Idle 重新开始
	SELECT   紧急停止：ready=false、清油门/转向、清 Link
	Triangle/Cross  档位 level ±LevelStep，并夹紧在 0..MaxLevel
	R1/R2    档位归零（按住即停车，相当于“点刹”）

摇杆：右摇杆 Y 前后（取反后前进为正）、左摇杆 X 转向、左摇杆 Y 手动云台。

失联语义：conn=false、清空摇杆缓存、LED 拉高；非 Link 模式下若配置了
StopOnLinkLoss（或当前是 Manual）立即撤销 ready，避免手柄断线后车辆继续跑。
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

	// 模式切换键：进入任何非 Link 模式都复位对应控制器，防止旧积分/旧相位残留。
	if a.ps2.ButtonPressed(gamepad.BtnL1) {
		a.mode = car.ModeManual
		a.avoider.Reset()
	}
	if a.ps2.ButtonPressed(gamepad.BtnL2) {
		a.mode = car.ModeTracker
		a.trackerPID.Reset()
		a.avoider.Reset()
	}
	if a.ps2.ButtonPressed(gamepad.BtnSquare) {
		a.mode = car.ModeAuto
		a.avoider.Reset()
	}
	// START 是唯一的“人工使能”入口；Auto 使能瞬间复位避障，避免沿用旧扫描结果。
	if a.ps2.ButtonPressed(gamepad.BtnStart) {
		a.ready = !a.ready
		if a.ready && a.mode == car.ModeAuto {
			a.avoider.Reset()
		}
	}
	// SELECT 为紧急停止：撤销使能并清理 Link 指令，防止恢复后继续执行旧目标。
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

	// Stick 已做中位死区并归一化到约 -90..90；RY 向上为负，取反使前进为正。
	a.stickY = -a.ps2.Stick(gamepad.AxisRY)
	a.stickX = a.ps2.Stick(gamepad.AxisLX)
	a.sonarStick = a.ps2.Stick(gamepad.AxisLY)
}

// updateIMU 每 20ms 积分一次偏航角。Update 内部按真实时间差积分，
// 校准后的零偏与死区在此生效；结果单位 0.01°，右转为正（由 MPUYawSign 决定）。
func (a *app) updateIMU() {
	if a.mpu == nil {
		return
	}
	s := a.mpu.Update()
	a.yawCenti = s.YawCentiDeg
}

/*
control 是 20ms 控制环：先做统一安全门控，再按模式计算油门/转向，
最后通过 applyAckermann 转成舵机脉宽与左右轮目标百分比。

DriveAllowed 规则（见 pkg/car/control.go）：

	ready=false                 一律禁止；
	Link                        允许（由 UART 保活，不依赖 PS2）；
	Manual                      必须 conn=true；
	Tracker/Auto 且 StopOnLinkLoss=true  也必须 conn=true。

禁止时立即 zero 目标并 stop()，不进入任何模式逻辑。

模式说明：

	Manual  摇杆 × level 缩放；红外触发时油门限制到 ObstacleThrottleCap；
	        云台由左摇杆手动控制。
	Tracker 五路循迹误差经 PID 得到转向，油门固定为 level；云台回中。
	Auto    Avoider 状态机接管（扫描/决策/转向/冷却），见 controlAuto。
	Link    上位机经 SetDrive/SetWheel 下发；超过 LinkTimeout(500ms) 无新指令
	        则强制回 Manual、撤销 ready、清 Link 并停车。
	default 未知模式按 Manual 处理并撤销 ready，属防御性兜底。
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
		irL, irR := a.irState()
		a.throttle, a.turn = car.ManualOutput(a.stickY, a.stickX, irL || irR, car.ManualConfig{
			Level:               a.level,
			SteeringGainPct:     a.cfg.SteeringGainPct,
			ObstacleThrottleCap: a.cfg.ManualObstacleThrottleCap,
		})
		a.applyAckermann(a.throttle, a.turn)
		a.setSonarPulse(car.ServoTurnPulse(a.sonarStick, a.cfg.Servo))
	case car.ModeTracker:
		a.trkErr = a.tracker.Read().Error
		a.throttle, a.turn = car.TrackerOutput(a.trkErr, a.level, a.trackerPID, a.cfg.Tracker)
		a.applyAckermann(a.throttle, a.turn)
		a.setSonarAngle(90)
	case car.ModeAuto:
		a.controlAuto(now)
	case car.ModeLink:
		// Link 保活只由 SetMode(3)/SetDrive/SetWheel 续期；Ping/Status 不算。
		if car.LinkExpired(now, a.lastLink, a.cfg.LinkTimeout) {
			a.mode = car.ModeManual
			a.ready = false
			a.throttle = 0
			a.turn = 0
			a.clearLink()
			a.stop()
			return
		}
		a.throttle, a.turn = car.LinkOutput(a.linkThrottle, a.linkTurn)
		a.applyAckermann(a.throttle, a.turn)
		a.setSonarAngle(90)
	default:
		a.mode = car.ModeManual
		a.ready = false
		a.throttle = 0
		a.turn = 0
		a.stop()
	}
}

/*
controlAuto 把传感器快照送入非阻塞避障状态机，并把输出落到执行器。

Avoider 的输入：

	NowMs       相对开机毫秒数（真实时间），用于各相位超时；
	DistanceMM  最近一次有效距离，-1 表示过期/无样本；
	SampleSeq   每来一个新距离样本 +1，扫描测量阶段靠它判断“新数据到达”；
	IRLeft/Right 红外位掩码，任一侧触发都会强制该侧 45°/90° 视为 0；
	YawCentiDeg/HasIMU 有 IMU 时用偏航增量判断转向到位；
	BaseThrottle 正常直行速度（即 level）。

状态序列：Idle → Stop → ScanServo → Settle(300ms) → Measure(等新样本，
150ms 超时记 999mm) → 下一个扫描角（左90/左45/右45/右90）→ Decide →
Turn → SettleAfterTurn → Cooldown → Idle。Decide 会综合四向距离与红外，
45° 与 90° 差距在 Prefer45HysteresisMM 内时优先 45°，四向都近则掉头 180°。
转向到位优先用偏航（YawToleranceCenti 5°），无 IMU/UseYaw=false 时用
Turn45Ms/Turn90Ms/Turn180Ms 时间兜底，二者任一满足即结束。

转向方式：

	TurnArc  状态机给出 ArcThrottle + ±100，经阿克曼混控走弧线；
	TurnTank 状态机输出 0，本函数直接让左右轮反向原地转（doTankTurn），
	         同时把遥测/OLED 的 throttle/turn 伪造成 ±100 以示真实转向方向。
*/
func (a *app) controlAuto(now time.Time) {
	irL, irR := a.irState()
	out := a.avoider.Update(car.AvoidInput{
		NowMs:        int64(now.Sub(a.start) / time.Millisecond),
		DistanceMM:   a.dist,
		SampleSeq:    a.distSeq,
		IRLeft:       irL,
		IRRight:      irR,
		YawCentiDeg:  a.yawCenti,
		HasIMU:       a.mpu != nil,
		BaseThrottle: a.level,
	})
	// 状态机每个相位都会给出期望云台角度（扫描点或回中 90°）。
	a.setSonarAngle(out.SonarAngle)

	if out.State == car.AvoidTurn && a.cfg.Avoid.TurnMode == car.TurnTank {
		a.doTankTurn(out.TurnLeft)
		// 遥测与 OLED 反映实际原地转向方向，避免显示为完全停止。
		a.throttle = 0
		a.turn = 100
		if out.TurnLeft {
			a.turn = -100
		}
		return
	}

	a.throttle = out.Throttle
	a.turn = out.Turn
	a.applyAckermann(a.throttle, a.turn)
}

/*
applyAckermann 把油门/转向映射为执行器目标：
 1. 前轮舵机：turn(-100..100) 线性映射到 TurnServo 的 1.166–1.833ms；
 2. 后轮目标：AckermannMix 让弯内侧轮降速、外侧轮保持（不是差速中心的
    ArcadeMix），结果作为 -100..100 的“目标轮速百分比”交给速度环。

这里不写任何 PWM；PWM 只由 speedTick 的闭环输出，保证限幅/斜坡/堵转统一。
*/
func (a *app) applyAckermann(throttle, turn int16) {
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(turn, a.cfg.TurnServo))
	left, right := car.AckermannMix(throttle, turn)
	a.speed.SetTarget(left, right)
}

/*
speedTick 每 50ms 执行一次闭环速度更新，是唯一写 TB6612 PWM 的地方。

流程：
 1. 未使能（ready=false）：目标/实际/输出全部清零，直接停车；
 2. 使能：每个轮子只调用一次 enc.Get() 读取“自上次读取以来的增量脉冲”，
    把原始脉冲交给 car.SpeedController.Update；
 3. SpeedController 内部做编码器符号修正、增量式 PID（系数放大 1000）、
    PWM 限幅、最小死区补偿、每周期 SlewLimit 斜坡限制与堵转检测；
 4. 把返回的 PWM 百分比写入 TB6612，并缓存 speedL/R 供遥测/OLED 使用；
 5. 若堵转锁定（PWM ≥ StallPWM 但连续 StallCycles 个周期脉冲过小），
    立即撤销 ready 并清零目标，必须人工重新使能。

为什么遥测不能调用 enc.Get()：HardwareEncoder.Get() 返回的是相对上次调用的
增量，并会更新内部的 lastCount。若遥测再读一次，会把本该属于速度环的脉冲
“偷走”，导致 PID 少算甚至判堵转。所以遥测只读 speed.Speeds() 缓存，
缓存在本函数 Update 时刷新。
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

// stop 立即清零轮速目标与 PWM，并把前轮舵机回中。
// 注意：不改变模式/ready，仅执行器层面的停车；状态清理由调用方负责。
func (a *app) stop() {
	a.speed.SetTarget(0, 0)
	a.driver.SetSpeed(0, 0)
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(0, a.cfg.TurnServo))
}

// clearLink 清空 Link 目标并把最后指令时间置零（零值视为已过期）。
func (a *app) clearLink() {
	a.linkThrottle = 0
	a.linkTurn = 0
	a.lastLink = time.Time{}
}

// doTankTurn 原地坦克转向：前轮先打到极限方向，左右轮以 TankSpeed 反向旋转。
// 仅用于 Auto 模式且 Avoid.TurnMode == TurnTank 时，转向结束后由状态机回正。
func (a *app) doTankTurn(left bool) {
	speed := a.cfg.Avoid.TankSpeed
	if left {
		a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(-100, a.cfg.TurnServo))
		a.speed.SetTarget(-speed, speed)
		return
	}
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(100, a.cfg.TurnServo))
	a.speed.SetTarget(speed, -speed)
}

// irState 从 SensorHub 的原子位掩码提取左右红外状态（bit0 左、bit1 右）。
// 位掩码由 GPIO 中断维护，读取不会阻塞，也不会与主循环竞争。
func (a *app) irState() (left, right bool) {
	mask := a.hub.SensorMask()
	return mask&(uint32(1)<<bitIRLeft) != 0,
		mask&(uint32(1)<<bitIRRight) != 0
}

// setSonarPulse 带缓存地写超声波云台脉宽：角度未变化时跳过 I2C 事务，
// 明显减少避障扫描/手动模式下的总线占用。直接通过协议写该通道后必须
// 调用 invalidateSonar 使缓存失效。
func (a *app) setSonarPulse(pulse int) {
	if pulse == a.lastSonarPulse {
		return
	}
	a.lastSonarPulse = pulse
	a.setServoPulse(a.cfg.UltrasonicChannel, pulse)
}

// setSonarAngle 把 0..180° 角度换算成脉宽并写入云台。
func (a *app) setSonarAngle(angle int) {
	a.setSonarPulse(car.ServoAnglePulse(angle, a.cfg.Servo))
}

/*
sendTelemetry 以 telemetryDiv×10ms 的周期发一帧 EVT/System/Telemetry。

16 字节载荷布局（大端）：

	0     u8  mode         0 Manual / 1 Tracker / 2 Auto / 3 Link
	1     u8  flags        见 currentTelemetry
	2     i8  throttle     -100..100
	3     i8  turn         -100..100
	4-5   u16 distance_mm  有效距离毫米；无样本/过期固定 0xFFFF
	6-7   u16 ir_mask      bit0 左红外、bit1 右红外
	8-9   u16 tracker_mask bit0..bit4 五路循迹（低电平=压线=1）
	10-11 i16 yaw_centi    偏航角 0.01°，右转为正
	12-13 i16 speed_l      左轮实际速度（脉冲/50ms，速度环缓存）
	14-15 i16 speed_r      右轮实际速度

实际速度必须来自速度环缓存：encoder.Get() 会消费增量并更新 lastCount，
若在这里读取会把脉冲从 PID 手里抢走，导致测速失真或误判堵转。
序列号每帧 +1，主机可据此判断是否丢帧或停留在旧数据。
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

// currentTelemetry 汇总当前状态为协议 Telemetry 结构，供周期上报和
// System.Status 响应共用（两者载荷完全一致）。
//
// flags 位定义：
//
//	Ready       ready=true（允许驱动）
//	PS2         手柄在线
//	Avoiding    Auto 模式且避障状态机不在 Idle
//	Obstacle    任一红外触发，或有效距离小于 Avoid.ThresholdMM
//	IMU         MPU6050 已初始化
//	LineActive  任一循迹探头压线（mask != 0）
//	Link        当前处于 Link 模式
//
// 距离无效（-1/过期/超范围）统一编码为 0xFFFF，避免主机把 -1 当有效值。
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
	if a.mode == car.ModeAuto && a.avoider.State() != car.AvoidIdle {
		flags |= protocol.FlagAvoiding
	}
	irL, irR := a.irState()
	if irL || irR || (a.dist >= 0 && a.dist < a.cfg.Avoid.ThresholdMM) {
		flags |= protocol.FlagObstacle
	}
	if a.mpu != nil {
		flags |= protocol.FlagIMU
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
		IRMask:      uint16(a.hub.SensorMask()),
		TrackerMask: trackerMask,
		YawCentiDeg: int16(a.yawCenti),
		SpeedL:      a.speedL,
		SpeedR:      a.speedR,
	}
}

/*
draw 每 250ms 刷一屏 8 行调试信息。

OLED 为 128×64，按 8 像素分 8 行（row 0..7）；Proggy 小字体约 6px 宽，
每行约 21 个字符。ShowLine 对 row<0 或 row>7 直接丢弃（行裁剪），
超长文本由字体绘制自然裁掉屏幕右边界、不会换行，因此每行只放关键字段：

	0 AkeMan M:模式          1 Conn:PS2 在线 Rdy:使能
	2 Dist:距离(mm) OL/OR:左右红外
	3 Thr/Turn:控制输出      4 Yaw:偏航(0.01°) Lvl:档位
	5 Err:循迹误差 Avo:避障状态
	6 T:五路循迹原始电平    7 Spd L/R:实际轮速（脉冲/50ms）

整屏刷新约 20ms，属最低优先级任务，放在主循环最后执行。
*/
func (a *app) draw() {
	a.oled.Clear()
	a.oled.ShowLine(0, "AkeMan M:"+tool.Itoa(int(a.mode)))
	a.oled.ShowLine(1, "Conn:"+tool.BoolStr(a.conn)+" Rdy:"+tool.BoolStr(a.ready))
	irL, irR := a.irState()
	a.oled.ShowLine(2, "Dist:"+tool.Itoa(int(a.dist))+" OL:"+tool.BoolStr(irL)+" OR:"+tool.BoolStr(irR))
	a.oled.ShowLine(3, "Thr:"+tool.Itoa(int(a.throttle))+" Turn:"+tool.Itoa(int(a.turn)))
	a.oled.ShowLine(4, "Yaw:"+tool.Itoa(int(a.yawCenti))+" Lvl:"+tool.Itoa(int(a.level)))
	a.oled.ShowLine(5, "Err:"+tool.Itoa(int(a.trkErr))+" Avo:"+tool.Itoa(int(a.avoider.State())))
	a.oled.ShowLine(6, "T:"+tracking.PinState(a.tracker.Read().Pins))
	a.oled.ShowLine(7, "Spd L:"+tool.Itoa(int(a.speedL))+" R:"+tool.Itoa(int(a.speedR)))
	a.oled.Display()
}

/*
uartReceiver 独占 UART1 接收侧：逐字节喂给 protocol.Parser（帧状态机），
只有同步头/版本/长度/CRC/尾字节全部校验通过才产生一个 Packet。解析成功后
把包非阻塞写入深度 4 的 uartCmd；队列满则丢弃当前帧（控制命令通常重发，
宁可丢帧也不阻塞接收或主循环）。该 goroutine 只做组帧，不读写任何应用
状态；命令执行全部在主循环的 handleUART 中，天然避免锁与竞态。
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

// handleUART 在主循环每个 10ms 节拍开头排空命令队列，一次处理完当前已入队
// 的所有帧，保证 Stop/SetMode(Link) 等安全相关命令尽早生效。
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

// failSafe 进入最小失效保护循环：DWT 不可用或停摆后不再读取 PS2、
// 不再触发声呐、不再执行控制，只保持 UART 可达并周期上报无效距离。
// 该函数不返回；恢复正常运行只能通过复位。
func (a *app) failSafe(msg string) {
	a.ready = false
	a.conn = false
	a.throttle = 0
	a.turn = 0
	a.clearLink()
	a.stop()
	a.dist = -1

	uart.Write([]byte("[STM32] " + msg + "\r\n"))
	if a.oled != nil {
		a.oled.Clear()
		a.oled.ShowLine(0, "AkeMan")
		a.oled.ShowLine(1, msg)
		a.oled.Display()
	}

	// 该循环不依赖 DWT，用固定 10ms 睡眠维持节拍；dist 已置 -1，
	// 遥测中的距离会编码为 0xFFFF，主机据此识别失效保护状态。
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

/*
executeFailSafe 是失效保护下极简命令集：

	System.Ping / Status / Stop / SetTelemetry 可用；
	Chassis.Stop 可用；
	其余（含所有驱动、舵机、模式切换）一律回 NotReady。

不执行任何控制或舵机动作，只保证上位机能查询状态、调节遥测周期并停车。
*/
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
			a.sendResponse(p, protocol.ResultOK, nil)
		case protocol.CmdSystemSetTelemetry:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setTelemetryDiv(int(binary.BigEndian.Uint16(p.Payload[0:2])))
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
			a.sendResponse(p, protocol.ResultOK, nil)
			return
		}
		a.sendResponse(p, protocol.ResultNotReady, nil)
	default:
		a.sendResponse(p, protocol.ResultNotReady, nil)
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
	DevIMU       ReadYaw/ResetYaw（无 MPU 时 NotReady）

所有带载荷的命令先检查 p.Len，再按大端解析，长度不足返回 BadArg；
未知设备/命令返回 BadCmd；仅 Link 模式允许的驱动命令在其它模式返回
NotReady。普通命令处理成功后统一在函数末尾回 OK；Status/Read 类命令
提前返回带载荷的 OK。SetDrive/SetWheel 是 Link 的续期来源，Ping/Status
不续期。直接写舵机通道后调用 invalidateSonar 使云台脉动缓存失效。
*/
func (a *app) execute(p protocol.Packet, now time.Time) {
	switch p.Dev {
	case protocol.DevSystem:
		// 系统组：Stop 撤销使能；Ping 仅回 OK；Status 返回 16 字节遥测；
		// SetMode 切模式并复位对应状态；SetTelemetry 调节上报周期；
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
			// 模式值 0/1/2/3 = Manual/Tracker/Auto/Link；进入 Link 即视为
			// 上位机接管并使能，lastLink 立即续期；离开 Link 必须清旧目标。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			prev := a.mode
			switch car.Mode(p.Payload[0]) {
			case car.ModeManual:
				a.mode = car.ModeManual
				a.avoider.Reset()
			case car.ModeTracker:
				a.mode = car.ModeTracker
				a.trackerPID.Reset()
				a.avoider.Reset()
			case car.ModeAuto:
				a.mode = car.ModeAuto
				a.avoider.Reset()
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
			a.throttle = 0
			a.turn = 0
			if prev == car.ModeLink && a.mode != car.ModeLink {
				a.clearLink()
			}
		case protocol.CmdSystemSetTelemetry:
			// 载荷为毫秒，内部按 10ms 节拍量化并夹紧到 10..1000ms。
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setTelemetryDiv(int(binary.BigEndian.Uint16(p.Payload[0:2])))
		case protocol.CmdSystemSetReady:
			// 直接设置使能位；只影响 DriveAllowed，不改变当前模式。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.ready = p.Payload[0] != 0
		case protocol.CmdSystemReset:
			// 回到上电安全状态：Manual、未使能、停车、清 Link、避障复位。
			a.ready = false
			a.mode = car.ModeManual
			a.throttle = 0
			a.turn = 0
			a.clearLink()
			a.avoider.Reset()
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevChassis:
		// 底盘组：Stop 在任何模式都可用；SetDrive/SetWheel 只允许 Link
		// （作为保活续期），其余参数命令（PID/level/速度环）任意模式可用。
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
			// 左右轮百分比，先反解为油门/转向，再走统一的阿克曼混控。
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
			// 循迹 PID 系数（i16，内部放大 1000 倍），写入后必须 Reset，
			// 否则旧的积分与前两次误差会污染新参数。
			if p.Len < 6 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.trackerPID.Kp = int32(int16(binary.BigEndian.Uint16(p.Payload[0:2])))
			a.trackerPID.Ki = int32(int16(binary.BigEndian.Uint16(p.Payload[2:4])))
			a.trackerPID.Kd = int32(int16(binary.BigEndian.Uint16(p.Payload[4:6])))
			// 参数变更后清空积分/历史，避免旧状态影响新参数。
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
			// 速度环增量 PID 系数（非负 i16，内部放大 1000 倍）。
			// SetPID 内部会复位两个轮子的 PID/堵转计数并解锁。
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
			// 关闭闭环后 SpeedController 直接按目标百分比开环输出（仍含死区）。
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			enabled := p.Payload[0] != 0
			a.speed.SetEnabled(enabled)
			a.cfg.Speed.Enabled = enabled
		case protocol.CmdChassisSetMaxPulses:
			// 满速时 50ms 的编码器脉冲数，是速度环的标尺；必须实测后写入，
			// 0 会使目标速度恒为 0，故直接拒绝。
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
		// 通道 0 使用 TurnServo 的窄脉宽范围，其余通道使用 Servo 范围；
		// 直接写脉宽可能改变云台角度，因此写完要使云台缓存失效。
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
			a.invalidateSonar(ch)
		case protocol.CmdSteeringSetPulse:
			// 载荷为微秒，固件乘 1000 转纳秒，再由 PulseToTick 夹紧到通道范围。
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
			a.invalidateSonar(ch)
		case protocol.CmdSteeringCenter:
			// 中位统一为 90°；前轮通道会被映射到 1.5ms 附近。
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
			a.invalidateSonar(ch)
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSonar:
		// 超声波组：Read 返回缓存的最近有效距离（毫米）；无样本/过期回 0xFFFF。
		// SetServoAngle 只移动云台，不触发测量（周期 50ms 自动触发）。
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
			a.invalidateSonar(a.cfg.UltrasonicChannel)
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

	case protocol.DevIMU:
		// IMU 组：arcade 无此设备；akeman 未初始化 MPU 时回 NotReady。
		if a.mpu == nil {
			a.sendResponse(p, protocol.ResultNotReady, nil)
			return
		}
		switch p.Cmd {
		case protocol.CmdIMUReadYaw:
			// 偏航角为 int32，单位 0.01°（大端），右转为正。
			var pl [4]byte
			binary.BigEndian.PutUint32(pl[:], uint32(a.yawCenti))
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdIMUResetYaw:
			a.mpu.ResetYaw()
			a.yawCenti = 0
			// Auto 的转向闭环依赖偏航增量；清零后从 Idle 重新开始，避免沿用旧基准。
			if a.mode == car.ModeAuto {
				a.avoider.Reset()
			}
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	default:
		a.sendResponse(p, protocol.ResultBadCmd, nil)
		return
	}

	a.sendResponse(p, protocol.ResultOK, nil)
}

// sendResponse 构造 RSP 帧：载荷首字节固定为结果码，其后可选响应数据
// （如 Status 的 16 字节遥测、Sonar 的 2 字节距离）。Dev/Cmd/Seq 原样
// 回显请求，主机据此匹配请求与响应。帧使用栈上缓冲，无堆分配。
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

// setServoPulse 写单通道脉宽：通道 TurnChannel 使用窄范围 TurnServo，
// 其余通道（云台等）使用通用 Servo；PulseToTick 负责反向安装时的高低端
// 归一化与越界夹紧，防止舵机被顶死。
func (a *app) setServoPulse(ch uint8, pulseNs int) {
	cfg := a.cfg.Servo
	if ch == a.cfg.TurnChannel {
		cfg = a.cfg.TurnServo
	}
	a.servos.SetPhased(ch, 0, car.PulseToTick(pulseNs, cfg))
}

// setServoAngle 把 0..180° 角度换算成脉宽；通道选择规则同 setServoPulse。
func (a *app) setServoAngle(ch uint8, angle int) {
	cfg := a.cfg.Servo
	if ch == a.cfg.TurnChannel {
		cfg = a.cfg.TurnServo
	}
	a.setServoPulse(ch, car.ServoAnglePulse(angle, cfg))
}

// invalidateSonar 在 UART 直接写超声波舵机后使 setSonarPulse 的缓存失效，
// 避免后续自动控制误以为舵机仍停留在缓存角度。只在直接写路径调用。
func (a *app) invalidateSonar(ch uint8) {
	if ch == a.cfg.UltrasonicChannel {
		a.lastSonarPulse = -1
	}
}

// setTelemetryDiv 把毫秒周期换算成 10ms 节拍分频，夹紧到 1..100
// 即 10..1000ms；过小会挤占控制/速度环的串口带宽，过大则状态更新不及时。
func (a *app) setTelemetryDiv(ms int) {
	div := ms / 10
	if div < 1 {
		div = 1
	}
	if div > 100 {
		div = 100
	}
	a.telemetryDiv = div
}
