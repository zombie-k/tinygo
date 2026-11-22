package motor

import (
	"github.com/zombie-k/tinygo/legacy/pkg/encoder"
	"github.com/zombie-k/tinygo/legacy/pkg/pid"
	"machine"
	"strconv"
)

type Controller struct {
	driver *L298N
	encL   encoder.Encoder
	encR   encoder.Encoder

	// pid
	pidL *pid.Controller
	pidR *pid.Controller

	spec *Spec

	currL, currR     int16 // 当前平滑后的速度
	targetL, targetR int16 // 目标速度

	// 当前实时速度 (脉冲数/周期)
	// 例如：周期20ms，读到10个脉冲 -> 速度就是 500脉冲/秒
	// 每次 Update 自动更新，供外部读取 (例如遥测发送)
	SpeedL int16
	SpeedR int16

	// 堵转保护
	stallCountL int16
	stallCountR int16
	isLocked    bool // 是否因堵转而锁定停机

	usePID bool

	// 失控保护
}

func NewMotorController(driver *L298N, encL, encR encoder.Encoder, spec *Spec) *Controller {
	// PID 参数：
	// 光电码盘脉冲少，数据跳变大，微分项(Kd)不能太大，否则容易震荡
	// 比例项(Kp)需要稍大以维持扭矩
	// pk = 2, ki = 0.8, kd = 0.05
	// 如果差异太大，也可以把 PID 系数放进 MotorSpec 里
	pidL := pid.New(500, 800, 0)
	pidR := pid.New(500, 800, 0)

	c := &Controller{
		driver: driver,
		encL:   encL,
		encR:   encR,
		pidL:   pidL,
		pidR:   pidR,
		usePID: true,
		spec:   spec,
	}
	c.Reset()
	return c
}

// SetTarget 设置目标速度
func (c *Controller) SetTarget(left, right int16) {
	c.targetL = left
	c.targetR = right

	if left == 0 && right == 0 {
		c.Reset()
	}
}

// SetArcadeDrive 差速控制混合算法 (Arcade Drive / 街机模式)
// throttle (油门): -100(后退) ~ 100(前进)
// turn (转向):     -100(左旋) ~ 100(右旋)
func (c *Controller) SetArcadeDrive(throttle, turn int16) {
	// 混合算法
	// 左轮 = 油门 + 转向
	// 右轮 = 油门 - 转向
	left := int32(throttle) + int32(turn)
	right := int32(throttle) - int32(turn)

	c.SetTarget(clamp(int16(left)), clamp(int16(right)))
}

func (c *Controller) UpdateOptical(uart *machine.UART) {
	rawL := c.encL.Get()
	rawR := c.encR.Get()

	// 2. 赋予方向符号
	// 因为单通道光耦无法检测方向，我们假设：
	// 如果当前我们在驱动电机正转(currentL > 0)，那么读到的速度也是正的。
	// 如果当前我们在驱动电机反转(currentL < 0)，那么读到的速度就是负的。
	// 这在电机被外力强行反推时会失效。
	var speedL, speedR int32
	if c.spec.UseSoftwareDirection {
		speedL = rawL
		if c.currL < 0 {
			speedL = -rawL
		}
		speedR = rawR
		if c.currR < 0 {
			speedR = -rawR
		}
	} else {
		speedL = rawL
		speedR = rawR
	}

	c.SpeedL = int16(speedL)
	c.SpeedR = int16(speedR)

	if !c.usePID {
		uart.Write([]byte("currL:" + strconv.Itoa(int(c.currL)) + "\r\n"))
		c.currL = avoidDeadZone(c.targetL, c.spec.MinPWM)
		c.currR = avoidDeadZone(c.targetR, c.spec.MinPWM)
		c.driver.SetSpeed(c.currL, c.currR)
		return
	}

	if c.isLocked {
		c.driver.Stop()
		return
	}
	if abs(c.currL) > 50 && rawL < 1 {
		c.stallCountL++
	} else {
		c.stallCountL = 0
	}
	if abs(c.currR) > 50 && rawR < 1 {
		c.stallCountR++
	} else {
		c.stallCountR = 0
	}
	if c.stallCountL > 20 || c.stallCountR > 20 {
		c.isLocked = true
		c.driver.Stop()
		return
	}

	// 4. PID 计算
	// 映射目标值：
	// 假设 TT 马达 + 20线码盘 + 双边沿触发 = 40 脉冲/圈
	// 假设全速约 2-3 圈/秒 -> 80-120 脉冲/秒
	// 20ms 周期 -> 1.6 - 2.4 脉冲 (非常少！)
	// *注意*：如果脉冲这么少，PID 会非常难调。
	//
	// 1. 增加 Update 周期到 50ms 或 100ms，积累更多脉冲。
	// 2. 或者只在目标速度较高时启用 PID，低速开环。
	setpointL := int32(c.targetL) * c.spec.MaxPulsesPerCycle / 100
	setpointR := int32(c.targetR) * c.spec.MaxPulsesPerCycle / 100

	incL := c.pidL.ComputeIncremental(setpointL, speedL)
	incR := c.pidR.ComputeIncremental(setpointR, speedR)

	// 5. 输出
	outL := int32(c.targetL) + incL/1000
	outR := int32(c.targetR) + incR/1000

	c.currL = avoidDeadZone(clamp(int16(outL)), c.spec.MinPWM)
	c.currR = avoidDeadZone(clamp(int16(outR)), c.spec.MinPWM)

	uart.Write([]byte("rawL:" + strconv.Itoa(int(rawL)) + ",rawR:" + strconv.Itoa(int(rawR)) + ",lock:" + strconv.FormatBool(c.isLocked) + "\r\n"))
	strCurL := "currL:" + strconv.Itoa(int(c.currL))
	strTarL := ",targetL:" + strconv.Itoa(int(c.targetL))
	strOutL := ",outL:" + strconv.Itoa(int(outL))
	strAdjL := ",adjL:" + strconv.Itoa(int(incL))
	uart.Write([]byte(strCurL + strTarL + strAdjL + strOutL + "\r\n"))

	c.driver.SetSpeed(c.currL, c.currR)
}

// Update 在主循环中调用 ( 20ms - 50ms)
// Quadrature encoder
func (c *Controller) Update() {
	// 1. 读取原始数据
	rawL := c.encL.Get()
	rawR := c.encR.Get()

	// 2. 标准化速度符号
	var speedL, speedR int32

	if c.spec.UseSoftwareDirection {
		// 光耦模式：根据当前 PWM 驱动方向推断符号
		speedL = rawL
		if c.currL < 0 {
			speedL = -rawL
		}
		speedR = rawR
		if c.currR < 0 {
			speedR = -rawR
		}
	} else {
		// 霍尔正交
		speedL = rawL
		speedR = rawR
	}

	c.SpeedL = int16(speedL)
	c.SpeedR = int16(speedR)

	if !c.usePID {
		c.currL = avoidDeadZone(c.targetL, c.spec.MinPWM)
		c.currR = avoidDeadZone(c.targetR, c.spec.MinPWM)
		c.driver.SetSpeed(c.currL, c.currR)
		return
	}

	// [堵转保护]
	if c.isLocked {
		c.driver.Stop()
		return
	}

	// 堵转检测
	// 默认为满速脉冲数的 10%，最小为 1
	stallThreshold := c.spec.MaxPulsesPerCycle / 10
	if stallThreshold < 1 {
		stallThreshold = 1
	}
	if abs(c.currL) >= 60 && abs32(speedL) < stallThreshold {
		c.stallCountL++
	} else {
		c.stallCountL = 0
	}
	if abs(c.currR) >= 60 && abs32(speedR) < stallThreshold {
		c.stallCountR++
	} else {
		c.stallCountR = 0
	}
	if c.stallCountL > 20 || c.stallCountR > 20 {
		c.isLocked = true
		c.driver.Stop()
		return
	}

	setpointL := int32(c.targetL) * c.spec.MaxPulsesPerCycle / 100
	setpointR := int32(c.targetR) * c.spec.MaxPulsesPerCycle / 100

	incL := c.pidL.ComputeIncremental(setpointL, speedL)
	incR := c.pidR.ComputeIncremental(setpointR, speedR)

	outL := int32(c.targetL) + (incL / 1000)
	outR := int32(c.targetR) + (incR / 1000)

	c.currL = avoidDeadZone(clamp(int16(outL)), c.spec.MinPWM)
	c.currR = avoidDeadZone(clamp(int16(outR)), c.spec.MinPWM)

	c.driver.SetSpeed(c.currL, c.currR)
}

// avoidDeadZone 将逻辑控制量 (-100~100) 映射到物理 PWM 区间
// 避开死区 [-min, min]
func avoidDeadZone(input int16, minPWM int16) int16 {
	if input == 0 {
		return 0
	}

	var output int32

	// 线性插值公式: Output = Min + (AbsInput * (100 - Min) / 100)
	// 这样 Input=1 时，Output=Min+1；Input=100 时，Output=100
	rangeSpan := int32(100 - minPWM)
	val := int32(minPWM) + (int32(abs(input)) * rangeSpan / 100)

	if input < 0 {
		output = -val
	} else {
		output = val
	}

	return int16(output)
}

func (c *Controller) Reset() {
	c.targetL = 0
	c.targetR = 0
	c.currL = 0
	c.currR = 0
	c.stallCountL = 0
	c.stallCountR = 0
	c.isLocked = false
	c.pidL.Reset()
	c.pidR.Reset()
	c.driver.Stop()
}

func (c *Controller) SetPIDEnable(enable bool) {
	c.usePID = enable
	c.Reset()
}

func (c *Controller) SetPID(kp, ki, kd int32) {
	c.pidL.Kp = kp
	c.pidL.Ki = ki
	c.pidL.Kd = kd
	c.pidL.Reset()

	c.pidR.Kp = kp
	c.pidR.Ki = ki
	c.pidR.Kd = kd
	c.pidR.Reset()
}

func abs(x int16) int16 {
	if x < 0 {
		return -x
	}
	return x
}

func abs32(x int32) int32 {
	if x < 0 {
		return -x
	}
	return x
}

func clamp(x int16) int16 {
	if x > 100 {
		return 100
	}
	if x < -100 {
		return -100
	}
	return x
}
