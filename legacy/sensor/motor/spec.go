package motor

// ==========================================
// 1. 电机规格配置 (Motor Specification)
// 用于屏蔽不同电机和编码器的物理差异
// ==========================================
type Spec struct {
	// JBG520 双边沿 x2, 双相 x2 => 4倍频
	// 电机参数: 11线霍尔, 减速比 19, 空载 530 RPM
	// 单圈脉冲 (输出轴) = 11 (基础) * 19 (减速比) * 4 (双相双边沿倍频) = 836 counts/rev
	//   每秒转速 (RPS) = 530 / 60 ≈ 8.833 rev/sec
	//   每秒脉冲 (PPS) = 8.833 * 836 ≈ 7384 counts/sec
	//   假设控制周期为 50ms (0.05s) ( main.go 中将 Ticker 设为 50ms)
	//   每周期最大脉冲 = 7384 * 0.05 ≈ 369.2

	// JBG520 双边沿 x2, 双相 x2 => 4倍频
	// 电机参数: 13线霍尔, 减速比 30, 空载 320 RPM
	// 单圈脉冲 (输出轴) = 13 (基础) * 30 (减速比) * 4 (双相双边沿倍频) = 1560 counts/rev
	//   每秒转速 (RPS) = 320 / 60 ≈ 5.3333 rev/sec
	//   每秒脉冲 (PPS) = 320 / 60 * 1560 ≈ 8320 counts/sec
	//   假设控制周期为 50ms (0.05s) ( main.go 中将 Ticker 设为 50ms)
	//   每周期最大脉冲 = 8320 * 0.05 ≈ 416

	// MaxPulsesPerCycle: 满速(PWM=100%)时，一个控制周期内的理论脉冲数
	// 用于 PID 前馈计算
	// JBG520霍尔 (50ms): ~370
	// TT马达光耦 (50ms): ~10
	MaxPulsesPerCycle int32

	// UseSoftwareDirection: 是否需要软件推断方向
	// False: 编码器自带方向 (如正交霍尔)，Get() 返回值带符号
	// True:  编码器无方向 (如单路光耦)，Get() 恒为正，需根据 PWM 方向修正符号
	UseSoftwareDirection bool

	MinPWM int16
}

// 预定义常见电机规格
var (
	// 11线 1：19减速比 530空载转速
	SpecJBG520R19L11RPM530 = &Spec{
		MaxPulsesPerCycle:    370,
		UseSoftwareDirection: false,
		MinPWM:               5,
	}

	SpecJBG520R30L13RPM320 = &Spec{
		MaxPulsesPerCycle:    416,
		UseSoftwareDirection: false,
		MinPWM:               5,
	}

	SpecTTMotor = &Spec{
		MaxPulsesPerCycle:    10,
		UseSoftwareDirection: true,
		MinPWM:               15,
	}
)
