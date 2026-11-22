// 本示例演示在 STM32F103C8T6 上使用 MPU6050 DMP 读取四元数并计算偏航角（0.01°）。
//
// 硬件连接（示例）：
//   - MPU6050 I2C 接 STM32 I2C1：SDA=PB7, SCL=PB6，AD0 接 GND（地址 0x68）
//
// 编译与烧录（需安装 TinyGo，target=bluepill）：
//
//	tinygo build -target bluepill ./examples/mpu6050dmp
//	tinygo flash -target bluepill ./examples/mpu6050dmp
//
// 引脚请在 I2CConfig 中按实际接线修改（Blue Pill 常用 PB6/PB7 作 I2C1）。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/legacy/sensor/mpu6050dmp"
)

func main() {
	// 1. 初始化 I2C（与 MPU6050 连接的引脚与速率）
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	time.Sleep(10 * time.Millisecond)

	// 2. 创建 DMP 设备并初始化（加载固件、使能 FIFO）
	dev := mpu6050dmp.New(machine.I2C1, mpu6050dmp.DefaultI2CAddress)
	if err := dev.Configure(); err != nil {
		// 初始化失败时可在此处理（如重试或告警）
		for {
			time.Sleep(time.Second)
		}
	}

	// 3. 主循环：轮询 FIFO，有完整包则解析四元数并计算 yaw（0.01°）
	for {
		ok, _ := dev.PacketAvailable()
		if !ok {
			time.Sleep(5 * time.Millisecond)
			continue
		}
		ok, _ = dev.GetFIFOPacket()
		if !ok {
			continue
		}
		// 从 42 字节包中解析四元数（int16 Q30）
		w, x, y, z := dev.GetQuaternionInt16()
		// 计算偏航角，单位 0.01°（-18000 ~ 18000 表示 -180.00° ~ 180.00°）
		yawCentiDeg := mpu6050dmp.YawCentiDegFromQuat(w, x, y, z)
		// 此处可：串口打印、OLED 显示、或用于 PID 控制等
		_ = yawCentiDeg
		time.Sleep(20 * time.Millisecond)
	}
}
