package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/legacy/pkg/display"
	"github.com/zombie-k/tinygo/legacy/pkg/ioctrl"
	"github.com/zombie-k/tinygo/legacy/sensor/motor"
	"machine"
	"runtime"
	"strconv"
	"time"
)

const MotorInterval = 100 * time.Millisecond

var (
	uart = machine.UART1
	led  = machine.LED
	i2c  = machine.I2C1

	// L298N 电机引脚定义 (TIM2 PWM)
	motorEnA = machine.PB8
	motorEnB = machine.PB9
	motorIn1 = machine.PA2
	motorIn2 = machine.PA3
	motorIn3 = machine.PA4
	motorIn4 = machine.PA5
	// 码表红外光耦测速传感器
	//motorEncA = machine.PB8
	//motorEncB = machine.PB9

	driver *motor.L298N
	oled   *display.OLED
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	display.RecoverI2C(machine.PB6, machine.PB7)
	i2c.Configure(machine.I2CConfig{Frequency: 400 * 1000})
	led.High()
}

func main() {
	//ctrl()
	l298n()
}

func ctrl() {
	time.Sleep(500 * time.Millisecond)
	uart.Write([]byte("STM32 Ready (Motor Enabled)...\r\n"))
	driver = motor.NewL298N(machine.TIM2, motorEnA, motorEnB, motorIn1, motorIn2, motorIn3, motorIn4)
	//motorCtrl := motor.NewMotorController(driver, motor.NewEncoder(motorEncA), motor.NewEncoder(motorEncB))
	//motorCtrl.Reset()
	driver.Stop()

	parser := ioctrl.NewParser()

	ticker := time.NewTicker(MotorInterval)
	defer ticker.Stop()
	for {
		if uart.Buffered() > 0 {
			b, _ := uart.ReadByte()
			ok, pkt := parser.Feed(b)
			if ok {
				switch pkt.Type {
				case ioctrl.DevMotor:
					switch pkt.Cmd {
					case ioctrl.MotorCmdSetSpeed:
						left := binary.BigEndian.Uint16(pkt.Payload[:2])
						right := binary.BigEndian.Uint16(pkt.Payload[2:4])
						driver.SetSpeed(int16(left), int16(right))
						//motorCtrl.SetTarget(int16(left), int16(right))
						uart.Write([]byte("left:" + strconv.Itoa(int(left)) + ", right:" + strconv.Itoa(int(right)) + "\r\n"))
					case ioctrl.MotorCmdStop:
						driver.Stop()
						//motorCtrl.Reset()
						uart.Write([]byte("stop\r\n"))
					}
				}
			}
		}
		time.Sleep(time.Millisecond)

		//select {
		//case <-ticker.C:
		//	motorCtrl.Update()
		//default:
		//	runtime.Gosched()
		//}
	}
}

func l298n() {
	time.Sleep(500 * time.Millisecond)
	uart.Write([]byte("\r\n=== STM32 Booting ===\r\n"))
	// 启动闪烁
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("STM32 Ready (Motor Enabled)...\r\n"))

	//_enA := optical.NewEncoder(motorEncA)
	//_enB := optical.NewEncoder(motorEncB)
	driver = motor.NewL298N(machine.TIM4, motorEnA, motorEnB, motorIn1, motorIn2, motorIn3, motorIn4)
	driver.Stop()
	oled = display.NewOLED(i2c, 0x3C)
	oled.ShowLine(0, "Hello TinyGo")
	oled.Display()

	parser := ioctrl.NewParser()

	ticker := time.NewTicker(MotorInterval)
	defer ticker.Stop()
	loopCount := 0

	for {
		if uart.Buffered() > 0 {
			b, _ := uart.ReadByte()
			ok, pkt := parser.Feed(b)
			if ok {
				led.Low() // 亮灯
				uart.Write([]byte("CMD OK"))
				if pkt.Type == ioctrl.DevMotor {
					uart.Write([]byte("motor:" + "\r\n"))
					switch pkt.Cmd {
					case ioctrl.MotorCmdSetSpeed:
						oled.Clear()
						left := int16(binary.BigEndian.Uint16(pkt.Payload[:2]))
						uart.Write([]byte("left:" + strconv.Itoa(int(left)) + "\r\n"))
						right := int16(binary.BigEndian.Uint16(pkt.Payload[2:4]))
						line1 := "Speed L: " + strconv.Itoa(int(left)) + ", R: " + strconv.Itoa(int(right))
						driver.SetSpeedLeft(int16(left))
						driver.SetSpeedRight(int16(right))
						oled.ShowLine(2, line1)
						oled.Display()
					case ioctrl.MotorCmdStop:
						driver.Stop()
					}
				}
				//time.Sleep(100 * time.Millisecond)
				led.High() // 灭灯
			}
		}
		select {
		case <-ticker.C:
			//pulse := _enA.Get()
			//pB := _enB.Get()
			//uart.Write([]byte("pA:" + strconv.Itoa(int(pulse)) + ", pB:" + strconv.Itoa(int(pB)) + "\r\n"))
			// 心跳灯：每 500ms 闪一次 (证明程序在跑)
			loopCount++
			if loopCount >= 25 { // 25 * 20ms = 500ms
				//led.Set(!led.Get())
				loopCount = 0
			}
		default:
			runtime.Gosched()
		}

	}
}
