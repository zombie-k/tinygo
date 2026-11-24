package main

import (
	"fmt"
	"machine"
	"strconv"
	"time"
)

// 定义脉冲范围 (单位: 纳秒)
// 如果你的舵机转不到 0度 或 180度，请调整这两个值
// SG90 通常是 500us ~ 2500us (即 500000ns ~ 2500000ns)
const (
	MIN_PULSE = 500 * 1000 // 0.5ms -> 0度
	MID_PULSE = 1500 * 1000
	MAX_PULSE = 2500 * 1000  // 2.5ms -> 180度
	PERIOD    = 20000 * 1000 // 20ms 周期
)

var inputBuffer = make([]byte, 0, 10)

func main() {
	//sg90()
	//t1()
	serials()
}

func serials() {
	led := machine.PC13
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	pwm := machine.TIM2
	pin := machine.PA0
	pwm.Configure(machine.PWMConfig{Period: PERIOD})
	ch, _ := pwm.Channel(pin)
	pwmTop := pwm.Top()

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	time.Sleep(time.Second)
	uart.Write([]byte("STM32 Ready! Send 0-180\r\n"))

	for {
		if uart.Buffered() > 0 {
			b, _ := uart.ReadByte()
			if b == '\r' || b == '\n' {
				if len(inputBuffer) > 0 {
					cmdStr := string(inputBuffer)
					inputBuffer = inputBuffer[:0]
					angle, err := strconv.Atoi(cmdStr)
					if err != nil {
						continue
					}
					uart.Write([]byte(fmt.Sprintf("OK: %d\r\n", angle)))

					led.Low()
					setAngle(pwm, ch, pwmTop, angle)
					led.High()
				}
			} else {
				if len(inputBuffer) < 10 && b >= '0' && b <= '9' {
					inputBuffer = append(inputBuffer, b)
				}
			}
		}
	}
}

func setServoRaw(pwm machine.TIM, ch uint8, top uint32, pulseUs int) {
	if pulseUs < MIN_PULSE {
		pulseUs = MIN_PULSE
	}
	if pulseUs > MAX_PULSE {
		pulseUs = MAX_PULSE
	}
	// 计算寄存器值: (目标微秒 / 周期微秒) * 计数器最大值
	// 周期 PERIOD_US = 20000
	val := uint32(int64(pulseUs) * int64(top) / int64(PERIOD))

	pwm.Set(ch, val)
	time.Sleep(500 * time.Millisecond)
	pwm.Set(ch, 0)
}

func setAngle(pwm machine.TIM, ch uint8, top uint32, angle int) {
	pulseNs := MIN_PULSE + angle*(MAX_PULSE-MIN_PULSE)/180
	setServoRaw(pwm, ch, top, pulseNs)
}

func sg90() {
	time.Sleep(time.Second * 2)
	println("系统启动...")

	pwm := machine.TIM2
	pin := machine.A0

	err := pwm.Configure(machine.PWMConfig{Period: PERIOD})
	if err != nil {
		println("PWM 配置失败:", err.Error())
		return
	}

	ch, err := pwm.Channel(pin)
	if err != nil {
		println("无法获取 PWM 通道:", err.Error())
		return
	}

	println("舵机测试开始 (0.5ms - 2.5ms)...")
	pwmTop := pwm.Top()

	println("pwmTop:", pwmTop)

	for {
		// 转到 0 度 (MIN_PULSE)
		println("Angle: 0")
		moveAndRelax(pwm, ch, pwmTop, MIN_PULSE)
		time.Sleep(time.Second)

		// 转到 90 度 (中间值)
		println("Angle: 90")
		moveAndRelax(pwm, ch, pwmTop, MID_PULSE)
		time.Sleep(time.Second)

		// 转到 180 度 (MAX_PULSE)
		println("Angle: 180")
		moveAndRelax(pwm, ch, pwmTop, MAX_PULSE)
		time.Sleep(time.Second)

		break
	}

	pwm.Set(ch, 0)
	time.Sleep(time.Second)
}

func setServo(pwm machine.TIM, ch uint8, top uint32, pulseNs int) {
	// 计算公式: (目标脉宽 / 周期总长) * 计数器最大值
	val := uint32(int64(pulseNs) * int64(top) / int64(PERIOD))
	pwm.Set(ch, val)
}

func t1() {
	// 1. 定义 PWM 引脚和定时器
	// PA0 对应的是 STM32 的 TIM2 (Timer 2)
	tim := machine.TIM2
	pin := machine.A0

	// 2.配置 PWM
	// 50Hz. period = 1s / 50 = 20ms = 20,000,000 ns
	err := tim.Configure(machine.PWMConfig{Period: 20000000})// 20ms

	if err != nil {
		println("PWM configure failed:", err.Error())
		return
	}

	// 3. 获取对应的通道 (PA0 通常是 TIM2 的 Channel 1)
	ch, err := tim.Channel(pin)
	if err != nil {
		println("PWM channel failed:", err.Error())
		return
	}

	println("舵机测试开始...")

	// 4. 计算 PWM 的占空比数值
	// TinyGo 的 PWM 使用 pwm.Top() 来表示周期的最大计数值。
	// 我们需要计算 1ms 和 2ms 对应 Top() 的多少比例。

	// PERIOD = 20ms
	// 1ms (0度) = 1/20 * PERIOD
	// 2ms (180度) = 2/20 * PERIOD

	timTop := tim.Top()
	minVal := timTop / 20
	maxVal := timTop / 10
	midVal := (minVal + maxVal) / 2

	for {
		println("Angle: 0")
		tim.Set(ch, minVal)
		time.Sleep(time.Second)

		println("Angle: 90")
		tim.Set(ch, midVal)
		time.Sleep(time.Second)

		println("Angle: 180")
		tim.Set(ch, maxVal)
		time.Sleep(time.Second)

		break
	}
	tim.Set(ch, midVal)
	time.Sleep(time.Second)
}

// moveAndRelax 移动并放松 (防抖神技)
// 1. 发送信号让舵机转过去
// 2. 等待它转到位
// 3. 将 PWM 设为 0 (停止发送波形)，舵机失去保持力，停止抖动
func moveAndRelax(pwm machine.TIM, ch uint8, top uint32, pulseNs int) {
	// 1. 发送位置信号
	setServo(pwm, ch, top, pulseNs)

	// 2. 给舵机一点时间转动 (SG90 转60度大约需要 0.1秒，给 0.5秒足够了)
	time.Sleep(time.Millisecond * 500)

	// 3. 切断信号 (占空比设为0)
	// 大多数模拟舵机接收不到信号就会“断电”，从而彻底消除抖动
	pwm.Set(ch, 0)
}
