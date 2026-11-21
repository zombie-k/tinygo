package main

import (
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
	"machine"
	"strconv"
	"time"
)

var (
	uart = machine.UART1
	led  = machine.LED

	mpu  *mpu6050.Dev
	oled *display.OLED

	mpuYawDeg int32 = 0
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	time.Sleep(time.Second * 1)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n[STM32] TinyGo Car System Booting MPU...\r\n"))

	if dwt.Enable() {
		uart.Write([]byte("[STM32] [Module] DWT Enabled.\r\n"))
	}

	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	time.Sleep(2000 * time.Millisecond)
	// MPU6050 与 I2C1 同总线 (PB6/PB7)，地址 0x68；水平/垂直安装见 mpu6050 包注释
	mpu = mpu6050.New(machine.I2C1)
	if err := mpu.Configure(); err != nil {
		uart.Write([]byte("[STM32] MPU6050 Configure failed\r\n"))
	}
	uart.Write([]byte("[STM32] MPU6050: 2s 后校准，请平放静止...\r\n"))
	time.Sleep(2 * time.Second)
	axis, _, _, _ := mpu.AutoSetYawAxis()
	_ = mpu.Calibrate()
	switch axis {
	case mpu6050.YawAxisX:
		uart.Write([]byte("[STM32] [Module] MPU6050 Loaded (yaw=X)\r\n"))
	case mpu6050.YawAxisY:
		uart.Write([]byte("[STM32] [Module] MPU6050 Loaded (yaw=Y)\r\n"))
	default:
		uart.Write([]byte("[STM32] [Module] MPU6050 Loaded (yaw=Z)\r\n"))
	}

	oled = display.NewOLED(machine.I2C1, 0x3C)
	oled.ShowLine(0, "Oled inited...")
	oled.Display()

	mpuTicker := time.NewTicker(10 * time.Millisecond)
	defer mpuTicker.Stop()

	mpuCnt := 0

	for {
		<-mpuTicker.C
		yaw, ax, ay, az, gx, gy, gz := mpu.Update()
		if mpuCnt%10 == 0 {
			oled.Clear()
			println("角度[Yaw]: " + strconv.Itoa(int(yaw)) + "° | 加速度[mg]: X:" + strconv.Itoa(int(ax)) +
				" Y:" + strconv.Itoa(int(ay)) + " Z:" + strconv.Itoa(int(az)) + " | 陀螺[°/s]: X:" + strconv.Itoa(int(gx)) +
				" Y:" + strconv.Itoa(int(gy)) + " Z:" + strconv.Itoa(int(gz)))
			oled.ShowLine(0, "MPU6050")
			oled.ShowLine(1, "Yaw:"+strconv.Itoa(int(yaw))+"")
			oled.ShowLine(2, "Acc :X:"+strconv.Itoa(int(ax))+",Y:"+strconv.Itoa(int(ay))+",Z:"+strconv.Itoa(int(az)))
			oled.ShowLine(3, "Gyro:X:"+strconv.Itoa(int(gx))+",Y:"+strconv.Itoa(int(gy))+",Z:"+strconv.Itoa(int(gz)))
			oled.Display()
		}
		mpuCnt++
	}
}
