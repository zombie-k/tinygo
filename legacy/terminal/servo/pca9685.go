package main

import (
	"machine"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

const (
	// 周期 20ms (50Hz)
	// 脉宽计算: (目标脉宽ms / 20ms) * 4096
	// 0.5ms = (0.5/20)*4096 ≈ 102
	// 2.5ms = (2.5/20)*4096 ≈ 512

	MIN_COUNT = 102 //
	MAX_COUNT = 512
	MAX_TOP   = 4095

	// 脉宽范围 (纳秒)

	MID_PULSE_US = 1500000
)

var buffer = make([]byte, 64)

func main() {
	_pca9685()
}
func _pca9685() {
	// 1. 初始化 I2C (PB6=SCL, PB7=SDA)
	i2c := machine.I2C1
	if err := i2c.Configure(machine.I2CConfig{
		Frequency: 400 * 1000, // 400kHz
	}); err != nil {
		println("i2c configure failed:", err)
		return
	}

	dev := pca9685.New(i2c, 0x40)
	if err := dev.Configure(pca9685.PWMConfig{Period: PERIOD_NS}); err != nil {
		println("i2c configure failed:", err)
		return
	}

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	time.Sleep(time.Second)
	uart.Write([]byte("PCA9685 Ready! Send 'SERVO:PWM:Yaw:Pitch'\r\n"))

	for {
		if uart.Buffered() > 0 {
			b, _ := uart.ReadByte()
			if b == '\r' || b == '\n' {
				if len(buffer) > 0 {
					// "SERVO:PWM:2500:548"
					parseAndRun(dev, buffer, uart)
					buffer = buffer[:0]
				}
			} else {
				buffer = append(buffer, b)
			}
		}
	}
}

// 手动解析逻辑，替代 strings.Split 和 strconv
// 格式: SERVO:PWM:2500000:1500000
func parseAndRun(dev pca9685.Dev, buf []byte, uart *machine.UART) {
	// 1. 简单检查前缀 "SERVO:PWM:"
	prefix := "SERVO:PWM:"
	if len(buf) < len(prefix) {
		return
	}

	// 简单的字符串比对
	for i := 0; i < len(prefix); i++ {
		if buf[i] != prefix[i] {
			return
		}
	}

	// 2. 提取后续部分 "2500:1500"
	dataPart := buf[len(prefix):]

	// 3. 手动分割和解析数字
	// 找到中间的冒号
	colonIndex := -1
	for i, c := range dataPart {
		if c == ':' {
			colonIndex = i
			break
		}
	}

	if colonIndex == -1 {
		return // 格式不对
	}

	// 解析 Yaw (冒号前面的)
	yawNs, _ := parseInt(dataPart[:colonIndex])
	// 解析 Pitch (冒号后面的)
	pitchNs, _ := parseInt(dataPart[colonIndex+1:])

	// 执行动作
	machine.LED.Low() // LED 亮
	println("yaw:", yawNs)
	println("pitch:", pitchNs)
	setServoPulse(dev, 0, yawNs)
	setServoPulse(dev, 1, pitchNs) // 如果需要动第二个舵机
	machine.LED.High()             // LED 灭

	// 简单的反馈 (不用 fmt)
	println("OK")
}

// 手写一个简单的字符串转整数函数，替代 strconv.Atoi
// 节省 Flash 空间
func parseInt(b []byte) (int, bool) {
	if len(b) == 0 {
		return 0, false
	}

	val := 0
	for _, digit := range b {
		if digit < '0' || digit > '9' {
			return 0, false // 包含非数字字符
		}
		val = val*10 + int(digit-'0')
	}
	return val, true
}
