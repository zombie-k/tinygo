package main

/*
Arcade 参数配置说明（编译期默认值；部分可被协议在运行时覆盖）

单位约定：
  - 脉宽：纳秒（ns）；角度：度（0..180）；周期/超时按字段后缀（Ns/Us/ms）。
  - level/油门/转向：-100..100 的百分比，不是 PWM。
  - PID 系数：内部统一放大 1000 倍的整数，调参时按“原始整数”填写。
  - 编码器速度：一个 50ms 控制周期内的增量脉冲数。

标定与安全警告：
  1. 本车为差速转向，没有前轮舵机；左右电机方向与编码器方向必须一致，
     否则 ArcadeMix 的转向符号与速度环符号会互相矛盾。
  2. MaxPulsesL/R 必须实车测量：满速直行 50ms 的脉冲数。填错会让 PID
     目标速度严重偏差（过小超速、过大无法起步）。
  3. EncoderSign 若与车轮实际方向相反，速度环会正反馈飞车，必须架空验证。
  4. 所有 PCA9685 通道共用 0.5–2.5ms 范围；云台端点仍需确认不顶死。
  5. 修改任何参数后先用低 level（如 30）试跑，问题记录到验证文档。
*/

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
	"machine"
)

// Config 是 arcade 的可调参数。
type Config struct {
	Servo                     car.ServoConfig   // 通用舵机：0.5–2.5ms（云台通道 1）
	UltrasonicChannel         uint8             // PCA9685 超声波云台通道，默认 1
	PeriodNs                  uint64            // PCA9685 PWM 周期（ns），50Hz=20ms
	MaxLevel                  int16             // 档位上限 0..100，默认 90
	LevelStep                 int16             // Triangle/Cross 每次调节的步进
	SteeringGainPct           int16             // 差速转向增益（%），100=不缩放
	ManualObstacleThrottleCap int16             // 无红外，保留字段用于兼容配置
	Tracker                   car.TrackerConfig // 循迹转向限幅与 PID
	LinkTimeout               time.Duration     // Link 指令有效期，默认 500ms
	StopOnLinkLoss            bool              // 非 Link 模式 PS2 失联是否撤销 ready
	Speed                     car.SpeedConfig   // 编码器闭环速度环参数
	STBY                      machine.Pin       // TB6612 待机引脚（可选）
	HasSTBY                   bool              // false=STBY 已硬件拉高
	MotorPeriodNs             uint64            // TB6612 PWM 周期，默认 20kHz
}

var defaultConfig = Config{
	// 通用舵机：500–2500µs 对应 0–180°，20ms 周期，PCA9685 12 位分辨率。
	// 通道 1 接超声波云台；本车无转向舵机，故没有 TurnServo 窄区间。
	Servo: car.ServoConfig{
		MinPulseNs:     500_000,
		MaxPulseNs:     2_500_000,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	UltrasonicChannel:         1,          // 通道 1：超声波云台
	PeriodNs:                  20_000_000, // 20ms = 50Hz，所有通道共用
	MaxLevel:                  90,         // 留 10% 余量；场地允许再提高
	LevelStep:                 10,         // Triangle/Cross 每按一次 ±10
	SteeringGainPct:           100,        // 差速转向不打折；发飘可降到 70–80
	ManualObstacleThrottleCap: 30,         // 无红外，当前不生效
	Tracker: car.TrackerConfig{
		// 循迹转向 = PID(err)/1000，再按 level 限幅：
		// maxTurn = clamp(level*TurnPerLevel, MaxTurnMin, MaxTurnMax)。
		MaxTurnMin:   30,  // 低速时也保留的最低转向能力
		MaxTurnMax:   100, // 转向上限
		TurnPerLevel: 2,   // level=90 时算得 180，被上限夹到 100
		PID: car.PIDConfig{
			Kp:          300,    // 误差约 -200..200，输出内部放大 1000
			Ki:          0,      // 有稳态偏移时再加（20–50）
			Kd:          800,    // 抑制左右摆动；过大会放大传感器噪声
			MaxIntegral: 100000, // 积分限幅，防止积分饱和
		},
	},
	// Link 保活：主机应 ≤200ms 发一次 SetDrive/SetWheel，500ms 留 2.5 倍余量；
	// 超时立即回 Manual、撤销 ready 并停车。Ping/Status 不续期。
	LinkTimeout:    500 * time.Millisecond,
	StopOnLinkLoss: true, // 手柄掉线即撤销 ready（Link 模式除外）
	// 编码器速度环：目标为 -100..100 的轮速百分比，反馈为 50ms 脉冲增量。
	// 增量 PID 系数放大 1000；输出经 MinPWM 死区、SlewLimit 斜坡后写 TB6612。
	Speed: car.SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      370, // 必须实测：满速直行 50ms 的左轮脉冲数
		MaxPulsesR:      370, // 必须实测：满速直行 50ms 的右轮脉冲数
		EncoderSignL:    1,   // 前进时脉冲递增填 1，递减填 -1
		EncoderSignR:    1,
		MinPWM:          5, // 电机死区补偿：非零目标至少给 5%
		Kp:              500,
		Ki:              800, // 增量式积分项负责消除静差
		Kd:              0,
		SlewLimit:       30, // 每 50ms PWM 最多变化 30%，抑制冲击
		StallPWM:        60, // PWM≥60% 且
		StallCycles:     20, // 连续 20 周期（1s）脉冲<MaxPulses/10 判堵转
		ControlPeriodMs: 50, // 文档用途；实际周期由调度器 tick%5 决定
	},
	// TB6612FNG：STBY 若已硬件上拉，HasSTBY=false；若接 GPIO，则填 STBY 并置 true。
	// PeriodNs=50,000ns 即 20kHz；旧 L298N 的 100Hz 默认已不再使用。
	STBY:          machine.Pin(0),
	HasSTBY:       false,
	MotorPeriodNs: 50_000,
}
