package main

import (
	"encoding/binary"
	"machine"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/pkg/ioctrl"
)

// 定义脉冲范围 (单位: 纳秒)
const (
	MIN_PULSE_NS = 544 * 1000   // 0.5ms -> 0度
	MAX_PULSE_NS = 2500 * 1000  // 2.5ms -> 180度
	PERIOD_NS    = 20000 * 1000 // 20ms 周期 (50Hz)
)

var (
	uart = machine.UART1
	led  = machine.LED

	// 使用 STM32 硬件定时器 TIM2
	pwm = machine.TIM2
	pin = machine.PA1 // 确保 PA1 是 TIM2 的通道之一 (TIM2_CH2)

	ch uint8
)

func init() {
	// 1. 初始化串口
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	// 2. 初始化 LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	// 3. 初始化 PWM 引脚
	// 注意：在 TinyGo 中，先 Configure PWM 再 Configure Pin 比较安全
	// 或者直接让 Channel() 函数接管引脚配置
	pin.Configure(machine.PinConfig{Mode: machine.PinOutput})

	// 4. 配置定时器
	err := pwm.Configure(machine.PWMConfig{Period: PERIOD_NS})
	if err != nil {
		println("PWM Config Error:", err.Error())
	}

	// 5. 获取通道 (这会自动把 PA1 设置为 PWM 模式)
	ch, err = pwm.Channel(pin)
	if err != nil {
		println("PWM Channel Error:", err.Error())
	}
}

func main() {
	// 启动延时
	time.Sleep(1 * time.Second)
	uart.Write([]byte("STM32 Native Servo Ready! Send 0-180\r\n"))

	parser := ioctrl.NewParser()

	// 主循环必须放在 main 里
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				continue
			}

			ok, pkt := parser.Feed(b)
			if ok {
				// 1. 检查设备类型
				if pkt.Type != ioctrl.DEV_SERVO {
					continue
				}

				led.Low() // 亮灯提示

				// 2. [修复] 检查具体的命令 (Cmd)，而不是 Type
				if pkt.Cmd == ioctrl.SERVO_CMD_SET_ANGLE {
					// 解析数据
					// 假设 Payload 前2字节是通道号(没用到)，后2字节是角度
					// channel := binary.BigEndian.Uint16(pkt.Payload[0:2])
					val := binary.BigEndian.Uint16(pkt.Payload[2:4])

					uart.Write([]byte("Angle: " + strconv.Itoa(int(val)) + "\r\n"))

					// 执行动作
					setServoAngle(int(val))
				}

				led.High()
			}
		}
		// 稍微休眠防止死循环空转
		// time.Sleep(1 * time.Millisecond)
	}
}

func setServoAngle(angle int) {
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	// 线性插值计算目标脉宽
	target := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(angle)/180

	setServoPulse(int(target))
}

func setServoPulse(pulseNs int) {
	if pulseNs > MAX_PULSE_NS {
		pulseNs = MAX_PULSE_NS
	}
	if pulseNs < MIN_PULSE_NS {
		pulseNs = MIN_PULSE_NS
	}

	// [核心修复] 使用 Top() 计算正确的寄存器值
	// 公式：寄存器值 = (目标脉宽 / 总周期) * 计数器最大值
	// 注意全用 uint64 防止乘法溢出
	top := uint64(pwm.Top())
	val := (uint64(pulseNs) * top) / uint64(PERIOD_NS)

	// 设置占空比
	pwm.Set(ch, uint32(val))
}
