package main

/*
AkeMan 参数配置说明（编译期默认值；部分可被协议在运行时覆盖）

单位约定：
  - 脉宽：纳秒（ns）；角度：度（0..180）；周期/超时按字段后缀（Ns/Us/ms）。
  - level/油门/转向：-100..100 的百分比，不是 PWM。
  - PID 系数：内部统一放大 1000 倍的整数，调参时按“原始整数”填写。
  - 编码器速度：一个 50ms 控制周期内的增量脉冲数。

标定与安全警告：
  1. 首次上电必须架起车轮，先确认转向方向、电机方向与舵机端点；
     错误的 TurnServo 端点可能把舵机顶到机械限位而烧毁。
  2. MaxPulsesL/R 必须实车测量：满速直行 50ms 的脉冲数。填错会让 PID
     目标速度严重偏差（过小超速、过大无法起步）。
  3. EncoderSign 若与车轮实际方向相反，速度环会正反馈飞车，必须架空验证。
  4. MPU6050 必须垂直安装并按实际方向设置 YawAxis/YawSign；方向相反时
     改符号而不是改控制算法。自动避障前先在 OLED/遥测确认 yaw 右转为正。
  5. 修改任何参数后先用低 level（如 30）试跑，问题记录到验证文档。
*/

import (
	"time"

	"github.com/zombie-k/tinygo/drivers/imu"
	"github.com/zombie-k/tinygo/pkg/car"
	"machine"
)

// Config 是 akeman 的可调参数。
type Config struct {
	Servo                     car.ServoConfig   // 超声波云台舵机：0.5–2.5ms（0..180°）
	TurnServo                 car.ServoConfig   // 前轮转向：1.166–1.833ms（-100..100）
	TurnChannel               uint8             // PCA9685 前轮转向通道，默认 0
	UltrasonicChannel         uint8             // PCA9685 超声波云台通道，默认 1
	PeriodNs                  uint64            // PCA9685 PWM 周期（ns），50Hz=20ms
	MaxLevel                  int16             // 档位上限 0..100，默认 90
	LevelStep                 int16             // Triangle/Cross 每次调节的步进
	SteeringGainPct           int16             // 手动转向增益（%），100=不缩放
	ManualObstacleThrottleCap int16             // 红外触发时手动油门上限（%）
	Tracker                   car.TrackerConfig // 循迹转向限幅与 PID
	LinkTimeout               time.Duration     // Link 指令有效期，默认 500ms
	StopOnLinkLoss            bool              // 非 Link 模式 PS2 失联是否撤销 ready
	MPUYawAxis                uint8             // 偏航积分轴：YawAxisY=垂直安装
	MPUYawSign                int32             // 偏航符号：+1 右转为正，装反改 -1
	Avoid                     car.AvoidConfig   // 自动避障状态机参数
	Speed                     car.SpeedConfig   // 编码器闭环速度环参数
	STBY                      machine.Pin       // TB6612 待机引脚（可选）
	HasSTBY                   bool              // false=STBY 已硬件拉高
	MotorPeriodNs             uint64            // TB6612 PWM 周期，默认 20kHz
}

var defaultConfig = Config{
	// 超声波云台：500–2500µs 对应 0–180°，20ms 周期，PCA9685 12 位分辨率。
	// TickResolution=4096 时，1.5ms 中位约对应 307 tick。
	Servo: car.ServoConfig{
		MinPulseNs:     500_000,
		MaxPulseNs:     2_500_000,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	// 前轮转向：只使用 1.166–1.833ms 的窄区间（约 ±30°），中心 1.5ms。
	// 机械中位不正时优先调舵机齿位；确需软件偏移时整体平移 Min/Max，
	// 保持跨度不变，避免改变转向灵敏度。
	TurnServo: car.ServoConfig{
		MinPulseNs:     1_166_666,
		MaxPulseNs:     1_833_333,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	TurnChannel:               0,          // 通道 0：前轮转向舵机
	UltrasonicChannel:         1,          // 通道 1：超声波云台
	PeriodNs:                  20_000_000, // 20ms = 50Hz，PCA9685 所有通道共用
	MaxLevel:                  90,         // 留 10% 余量；场地允许再提高
	LevelStep:                 10,         // Triangle/Cross 每按一次 ±10
	SteeringGainPct:           100,        // 高速发飘时降到 70–80
	ManualObstacleThrottleCap: 30,         // 红外触发时最多 30% 油门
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
	StopOnLinkLoss: true,         // 手柄掉线即撤销 ready（Link 模式除外）
	MPUYawAxis:     imu.YawAxisY, // 垂直安装，绕 Y 轴积分
	MPUYawSign:     1,            // 实车右转 yaw 增大；反向则改 -1
	// 自动避障：距离阈值 350mm；扫描顺序为左90/左45/右45/右90
	// （舵机角 180/135/45/0）。到位等 300ms 再测；150ms 无新样本按
	// 999mm（视为通畅）处理，避免状态机卡死。
	Avoid: car.AvoidConfig{
		ThresholdMM:          350,                     // 触发停车/扫描的距离
		ScanAngles:           [4]int{180, 135, 45, 0}, // 左90/左45/右45/右90
		SettleMs:             300,                     // 云台到位后的稳定等待
		MeasureTimeoutMs:     150,                     // 单方向测量超时
		Prefer45HysteresisMM: 100,                     // 45° 优先容差
		ArcThrottle:          60,                      // 弧线转向前进速度
		TankSpeed:            50,                      // 原地坦克转向轮速
		Turn45Ms:             2500,                    // 无 IMU/偏航无效时的时间兜底
		Turn90Ms:             3000,
		Turn180Ms:            4000,
		YawToleranceCenti:    500, // 到角容差 5.00°
		CooldownMs:           300, // 转向后直行且不检测障碍的时间
		SettleAfterTurnMs:    300, // 转向结束后停车稳定时间
		UseYaw:               true,
		TurnMode:             car.TurnArc, // 通过性差时改 TurnTank
	},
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
	// PeriodNs=50,000ns 即 20kHz，超出人耳听阈；L298N 旧默认 100Hz 已不再使用。
	STBY:          machine.Pin(0),
	HasSTBY:       false,
	MotorPeriodNs: 50_000,
}
