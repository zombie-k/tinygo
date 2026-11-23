// Command mpu6050 是 MPU6050 六轴/偏航积分的实机示例。
//
// 接线（PCB V2）：I2C1 SCL=PB6、SDA=PB7，地址 0x68（仅 AkeMan 安装）。
// 流程：New（写 PWR_MGMT_1）→ 首次 Update 探测健康 → 静止 2s → Calibrate
// （256 样本零偏）→ 每 100ms Update 并打印 yaw（0.01°）与健康位。
// 没有校准的 yaw 不能用于转向终止；校准失败时示例只打印 Healthy=0。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/mpu_example.elf ./firmware/examples/mpu6050
//	tinygo flash -target=bluepill ./firmware/examples/mpu6050
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/mpu6050"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[mpu] boot")

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	dev, err := mpu6050.New(machine.I2C1)
	if err != nil {
		demo.WriteLine("[mpu] New failed; check 0x68/PB6/PB7/3.3V")
		for {
			pins.LED.Set(!pins.LED.Get())
			time.Sleep(500 * time.Millisecond)
		}
	}
	// PCB 竖直安装时 yaw 轴用 Y；水平放置可改 YawAxisZ。
	dev.SetYawAxis(mpu6050.YawAxisY, 1)
	dev.Update()
	if !dev.Healthy() {
		demo.WriteLine("[mpu] not responding; IMU unusable")
		for {
			pins.LED.Set(!pins.LED.Get())
			time.Sleep(500 * time.Millisecond)
		}
	}

	demo.WriteLine("[mpu] keep still for 2s; calibrating")
	time.Sleep(2 * time.Second)
	dev.Calibrate()
	if !dev.Healthy() {
		demo.WriteLine("[mpu] calibration failed; yaw untrusted")
	} else {
		demo.WriteLine("[mpu] calibrated; yaw in 0.01 deg")
	}

	for {
		dev.Update()
		demo.WriteKV("[mpu] yaw", int(dev.GetYawCentiDeg()))
		if dev.Healthy() {
			demo.WriteLine("[mpu] healthy=1")
			pins.LED.High()
		} else {
			demo.WriteLine("[mpu] healthy=0")
			pins.LED.Low()
		}
		demo.SleepMS(100)
	}
}
