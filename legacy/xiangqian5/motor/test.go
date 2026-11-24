package main

import (
	"machine"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/sensor/motor"
	"tinygo.org/x/drivers/pca9685"
)

const MOTOR_INTERVAL = 100 * time.Millisecond
const PS2_INTERVAL = 50 * time.Millisecond
const (
	// 针对机械限位调整后的脉冲范围 (60度 ~ 120度)
	TURN_MIN_PULSE_NS = 1_166_666 // 1.167ms -> 约60度
	TURN_MAX_PULSE_NS = 1_833_333 // 1.833ms -> 约120度

	MIN_PULSE_NS = 500_000
	MID_PULSE_NS = 1_500_000
	MAX_PULSE_NS = 2_500_000
	PERIOD_NS    = 20_000_000
	PERIOD_US    = 20_000
)

// PCB V2
var (
	uart = machine.UART1
	led  = machine.LED

	// L298N 电机引脚定义 (TIM2 PWM)
	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB14
	AIN2 = machine.PB15
	BIN1 = machine.PB12
	BIN2 = machine.PB13

	// 码表红外光耦测速传感器
	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	// PS2 引脚
	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2
)

var (
	driver *motor.L298N
	oled   *display.OLED
	servos pca9685.Dev

	speedLimit int16 = 40
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	// 1. 上电缓冲
	time.Sleep(time.Second * 1)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n=== STM32 System Booting ===\r\n"))

	// 2. 智能 I2C 总线复位 (Smart Bus Recovery)
	// 解决 "timeout on bus ready" 的核心代码
	uart.Write([]byte("[Init] Checking I2C Bus State...\r\n"))
	scl := machine.PB6
	sda := machine.PB7

	// 先配置为输入上拉，检查总线当前状态
	// 正常情况下，SCL 和 SDA 都应该是 High
	scl.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	sda.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	time.Sleep(2 * time.Millisecond)

	sclState := "High"
	if !scl.Get() {
		sclState = "Low"
	}
	sdaState := "High"
	if !sda.Get() {
		sdaState = "Low"
	}
	uart.Write([]byte("[Init] Bus State: SCL=" + sclState + ", SDA=" + sdaState + "\r\n"))

	if !scl.Get() {
		uart.Write([]byte("[CRITICAL] SCL is stuck LOW! HARDWARE check required: Check Pull-up resistors or Short circuit.\r\n"))
		// 如果 SCL 真的短路了，后面的模拟也是白搭，但我们还是尝试一下
	}

	uart.Write([]byte("[Init] Forcing I2C Bus Reset...\r\n"))
	// SCL 设为输出 (我们控制时钟)
	scl.Configure(machine.PinConfig{Mode: machine.PinOutput})
	// SDA 设为输入 (依靠外部上拉或内部上拉，我们只负责读，不强推高电平，避免短路)
	sda.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	// 尝试发送最多 9 个时钟脉冲，尝试解开从机对 SDA 的锁定
	for i := 0; i < 9; i++ {
		if sda.Get() {
			// 如果 SDA 已经变高 (High)，说明从机释放了总线
			break
		}
		// 模拟时钟脉冲
		scl.Low()
		time.Sleep(10 * time.Microsecond)
		scl.High()
		time.Sleep(10 * time.Microsecond)
	}

	// 强制发送 STOP 信号 (SCL 高电平期间 SDA 由低变高)
	scl.Low()
	time.Sleep(10 * time.Microsecond)

	// 这里 SDA 切输出拉低，制造 STOP 的上升沿条件
	sda.Configure(machine.PinConfig{Mode: machine.PinOutput})
	sda.Low()
	time.Sleep(10 * time.Microsecond)

	scl.High()
	time.Sleep(10 * time.Microsecond)
	sda.High()
	time.Sleep(10 * time.Microsecond)

	// 释放引脚，恢复为输入模式，等待硬件 I2C 接管
	scl.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	sda.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	time.Sleep(10 * time.Millisecond)

	// 最后确认一下释放成功没
	if !scl.Get() || !sda.Get() {
		uart.Write([]byte("[CRITICAL] Bus Reset FAILED. Bus still stuck.\r\n"))
	} else {
		uart.Write([]byte("[Init] Bus Reset Complete (Lines High).\r\n"))
	}

	// 3. I2C 硬件初始化 (100kHz 最稳)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 100_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	time.Sleep(50 * time.Millisecond)

	// 4. I2C 设备扫描诊断
	uart.Write([]byte("[Init] Scanning I2C Devices...\r\n"))
	oledFound := checkI2C(0x3C, "OLED")
	pcaFound := checkI2C(0x40, "PCA9685")

	// 5. 模块初始化
	dwt.Enable()

	ps2 := remote.NewPlayStation(clk, sel, cmd, dat)
	uart.Write([]byte("[Init] PS2 Driver Loaded\r\n"))

	// PCA9685 初始化 (仅当检测到硬件时尝试)
	if pcaFound {
		servos = pca9685.New(machine.I2C1, 0x40)
		err := servos.Configure(pca9685.PWMConfig{Period: PERIOD_NS})
		if err != nil {
			uart.Write([]byte("[Error] PCA9685 Config Failed: " + err.Error() + "\r\n"))
		} else {
			uart.Write([]byte("[Success] PCA9685 Configured\r\n"))
			centerVal := uint32(MID_PULSE_NS/1000) * 4096 / PERIOD_US
			servos.SetPhased(0, 0, centerVal)
		}
	} else {
		uart.Write([]byte("[Warn] PCA9685 Skipped (Not Found)\r\n"))
	}

	// OLED 初始化 (仅当检测到硬件时尝试)
	if oledFound {
		oled = display.NewOLED(machine.I2C1, 0x3C)
		oled.ShowLine(0, "System Init...")
		oled.Display()
	} else {
		uart.Write([]byte("[Warn] OLED Skipped (Not Found)\r\n"))
	}

	// Motor
	driver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	driver.Stop()

	// 6. 手柄连接循环
	ticker := time.NewTicker(MOTOR_INTERVAL)
	defer ticker.Stop()
	ps2Ticker := time.NewTicker(PS2_INTERVAL)
	defer ps2Ticker.Stop()
	retry := 0

	println("正在寻找手柄...")
	for {
		if retry > 20 {
			println("未检测到手柄！")
			break
		}
		if ps2.ConfigGamepad(false, true) == 0 {
			println("手柄已连接，类型:", ps2.GetControllerType())
			break
		}
		retry++
		println("未发现手柄，0.5秒后重试...")
		time.Sleep(500 * time.Millisecond)
	}

	// 7. 主循环
	for {
		select {
		case <-ticker.C:
			// 心跳
		case <-ps2Ticker.C:
			if oledFound {
				oled.Clear()
				oled.ShowLine(0, "--- CONTROL ---")
			}

			if ps2.ReadGamepad(false, 0) {
				led.Low()
				if oledFound {
					oled.ShowLine(1, "STATUS: ONLINE")
				}

				if ps2.Button(remote.PSB_TRIANGLE) {
					speedLimit += 10
					if speedLimit >= 90 {
						speedLimit = 90
					}
				}
				if ps2.Button(remote.PSB_CROSS) {
					speedLimit -= 10
					if speedLimit <= 20 {
						speedLimit = 20
					}
				}

				rawThrottle := ps2.GetStick(remote.PSS_LY)
				rawSteering := ps2.GetStick(remote.PSS_LX)
				if ps2.Button(remote.PSB_R2) || ps2.Button(remote.PSB_R1) || ps2.Button(remote.PSB_START) {
					rawThrottle = 0
					rawSteering = 0
				}

				if pcaFound {
					UpdateCarState(rawThrottle, rawSteering)
				} else {
					// 如果 PCA9685 没连上，只控制电机，防止程序崩
					effectiveThrottle := int32(rawThrottle) * int32(speedLimit) / 100
					// 简单差速
					driver.SetArcadeDrive(int16(effectiveThrottle), 0)
				}

				if oledFound {
					oled.ShowLine(3, "Thr: "+strconv.Itoa(int(rawThrottle)))
					oled.ShowLine(4, "Str: "+strconv.Itoa(int(rawSteering)))
					oled.ShowLine(5, "Limit: "+strconv.Itoa(int(speedLimit)))
				}
			} else {
				if oledFound {
					oled.ShowLine(1, "STATUS: LOST")
				}
				led.High()
				driver.Stop()
			}
			if oledFound {
				oled.Display()
			}
		}
	}
}

// 辅助函数：检测 I2C 设备是否存在
func checkI2C(addr uint8, name string) bool {
	// 尝试向地址写 0 字节数据，如果有 ACK 则设备存在
	err := machine.I2C1.Tx(uint16(addr), []byte{}, nil)
	if err != nil {
		uart.Write([]byte("[Check] " + name + " (0x" + strconv.FormatInt(int64(addr), 16) + ") -> MISSING/ERROR\r\n"))
		return false
	} else {
		uart.Write([]byte("[Check] " + name + " (0x" + strconv.FormatInt(int64(addr), 16) + ") -> OK\r\n"))
		return true
	}
}

func UpdateCarState(throttle, turn int16) {
	// 1. 舵机控制
	pulseNs := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(turn+100)/200
	if pulseNs > TURN_MAX_PULSE_NS {
		pulseNs = TURN_MAX_PULSE_NS
	}
	if pulseNs < TURN_MIN_PULSE_NS {
		pulseNs = TURN_MIN_PULSE_NS
	}
	val := uint32(pulseNs/1000) * 4096 / PERIOD_US
	if val > 4095 {
		val = 4095
	}
	servos.SetPhased(0, 0, val)

	// 2. 电机控制 (差速转向)
	baseSpeed := int32(throttle) * int32(speedLimit) / 100
	var leftSpeed, rightSpeed int32

	// 阿克曼差速逻辑
	if turn > 0 { // 向右转
		leftSpeed = baseSpeed
		rightSpeed = baseSpeed * int32(100-turn) / 100
	} else { // 向左转
		rightSpeed = baseSpeed
		leftSpeed = baseSpeed * int32(100+turn) / 100
	}
	driver.SetSpeed(int16(leftSpeed), int16(rightSpeed))
}
