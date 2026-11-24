package main

import (
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	remote "github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/sensor/motor"
	"machine"
	"strconv"

	//"strconv"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

const MOTOR_INTERVAL = 100 * time.Millisecond
const PS2_INTERVAL = 50 * time.Millisecond
const (
	MIN_PULSE_NS = 500_000
	MID_PULSE_NS = 1500_000
	MAX_PULSE_NS = 2500_000
	PERIOD_NS    = 20_000_000
	PERIOD_US    = 20_000
)

// PCB V2
var (
	uart = machine.UART1
	led  = machine.LED
	i2c  = machine.I2C1

	// L298N 电机引脚定义 (TIM2 PWM)
	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB14
	AIN2 = machine.PB15
	//BIN1 = machine.PB13
	//BIN2 = machine.PB12
	BIN1 = machine.PB12
	BIN2 = machine.PB13
	// 码表红外光耦测速传感器
	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2
)

var (
	driver *motor.L298N
	oled   *display.OLED
	servos pca9685.Dev
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	l298n()
}

var buf [128]byte

func l298n() {
	time.Sleep(time.Second * 1)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n=== STM32 Motor Booting ===\r\n"))

	//display.RecoverI2C(machine.PB6, machine.PB7)

	// 解决 "timeout on bus ready" 的核心代码
	uart.Write([]byte("[Init] Checking I2C Bus State...\r\n"))
	scl := machine.PB6
	sda := machine.PB7

	// 先配置为输入上拉，检查总线当前状态
	// 如果这里 SDA 读到 Low，说明确实有从机卡死了总线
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

	uart.Write([]byte("[Init] Forcing I2C Bus Reset...\r\n"))
	// SCL 设为输出 (我们控制时钟)
	scl.Configure(machine.PinConfig{Mode: machine.PinOutput})
	// SDA 设为输入 (依靠外部上拉或内部上拉，我们只负责读，不强推高电平，避免短路)
	sda.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	// 尝试发送最多 9 个时钟脉冲，尝试解开从机对 SDA 的锁定
	for i := 0; i < 9; i++ {
		if sda.Get() {
			// 如果 SDA 已经变高 (High)，说明从机释放了总线，没必要继续了
			break
		}
		// 模拟时钟脉冲
		scl.Low()
		time.Sleep(10 * time.Microsecond)
		scl.High()
		time.Sleep(10 * time.Microsecond)
	}

	// 强制发送 STOP 信号 (SCL 高电平期间 SDA 由低变高)
	// 1. SCL 拉低，准备改变 SDA
	scl.Low()
	time.Sleep(10 * time.Microsecond)

	// 2. SDA 拉低 (需要切换为输出模式)
	sda.Configure(machine.PinConfig{Mode: machine.PinOutput})
	sda.Low()
	time.Sleep(10 * time.Microsecond)

	// 3. SCL 拉高
	scl.High()
	time.Sleep(10 * time.Microsecond)

	// 4. SDA 拉高 (发送 STOP)
	sda.High()
	time.Sleep(10 * time.Microsecond)

	// 释放引脚，恢复为输入模式，等待硬件 I2C 接管
	scl.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	sda.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	uart.Write([]byte("[Init] Bus Reset Complete.\r\n"))

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 100_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	dwt.Enable()

	checkI2C(0x3C, "OLED")
	checkI2C(0x40, "PCA9685")

	ps2 := remote.NewPlayStation(clk, sel, cmd, dat)
	uart.Write([]byte("PlayStation2 Initialized: CLK->PA5, SEL->PA4, CMD->PA3, DAT->PA2\r\n"))

	servos = pca9685.New(machine.I2C1, 0x40)
	err := servos.Configure(pca9685.PWMConfig{Period: PERIOD_NS})
	println("pca9685", err)

	oled = display.NewOLED(machine.I2C1, 0x3C)
	oled.ShowLine(0, "Hello TinyGo")
	oled.Display()

	driver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	driver.Stop()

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
		// config_gamepad(压力感应, 震动)
		// 返回值 0 代表成功
		if ps2.ConfigGamepad(false, true) == 0 {
			println("手柄已连接，类型:", ps2.GetControllerType())
			break
		}
		retry++
		println("未发现手柄，0.5秒后重试...")
		time.Sleep(500 * time.Millisecond)
	}

	for {
		select {
		case <-ticker.C:
		//pulse := _enA.Get()
		//pB := _enB.Get()
		//uart.Write([]byte("pA:" + strconv.Itoa(int(pulse)) + ", pB:" + strconv.Itoa(int(pB)) + "\r\n"))
		// 心跳灯：每 500ms 闪一次 (证明程序在跑)
		case <-ps2Ticker.C:
			oled.Clear()
			oled.ShowLine(0, "Hello TinyGo")

			if ps2.ReadGamepad(false, 0) {
				led.Low()
				oled.ShowLine(1, "--- PS2 Connected ---")

				//lx := ps2.GetStick(remote.PSS_LX)
				lx := ps2.Analog(remote.PSS_LX)
				ly := ps2.GetStick(remote.PSS_LY)
				rx := ps2.GetStick(remote.PSS_RX)
				ry := ps2.GetStick(remote.PSS_RY)

				pulseNs := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(ps2.Analog(remote.PSS_LX))/255
				if pulseNs > MAX_PULSE_NS {
					pulseNs = MAX_PULSE_NS
				}
				if pulseNs < MIN_PULSE_NS {
					pulseNs = MIN_PULSE_NS
				}

				if ps2.Button(remote.PSB_L1) || ps2.Button(remote.PSB_L2) {
					pulseNs = MID_PULSE_NS
				}
				if ps2.Button(remote.PSB_R1) || ps2.Button(remote.PSB_R2) {
					ly = 0
					ry = 0
				}
				if ps2.Button(remote.PSB_START) {
					pulseNs = MID_PULSE_NS
					ly = 0
					ry = 0
				}

				val := uint32(pulseNs/1000) * 4096 / PERIOD_US
				if val > 4095 {
					val = 4095
				}
				oled.ShowLine(6, "top :"+strconv.Itoa(int(servos.Top()))+", val:"+strconv.Itoa(int(val)))
				servos.SetPhased(0, 0, val)

				oled.ShowLine(4, "Joy-Left("+strconv.Itoa(int(lx))+", "+strconv.Itoa(int(ly))+")")
				oled.ShowLine(5, "Joy-Right("+strconv.Itoa(int(rx))+", "+strconv.Itoa(int(ry))+")")

				driver.SetSpeed(ly, ry)
			} else {
				oled.ShowLine(1, "-- PS2 Disconnected --")
				led.High()
				driver.Stop()
			}
			oled.Display()
		}
	}
}

// 辅助函数：检测 I2C 设备是否存在
func checkI2C(addr uint8, name string) {
	// 尝试向地址写 0 字节数据，如果有 ACK 则设备存在
	err := machine.I2C1.Tx(uint16(addr), []byte{}, nil)
	if err != nil {
		uart.Write([]byte("[Check] " + name + " (0x" + strconv.FormatInt(int64(addr), 16) + ") -> MISSING/ERROR\r\n"))
	} else {
		uart.Write([]byte("[Check] " + name + " (0x" + strconv.FormatInt(int64(addr), 16) + ") -> OK\r\n"))
	}
}
