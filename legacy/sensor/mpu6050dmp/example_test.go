// 本文件提供 DMP 包的使用示例与单元测试（无需真实硬件即可运行解析与 yaw 计算）。

package mpu6050dmp

import (
	"fmt"
)

// ExampleGetQuaternionInt16FromPacket 演示如何从 42 字节 FIFO 包中解析四元数。
// 包内布局：W [0:2], X [4:6], Y [8:10], Z [12:14]，大端 int16，Q30 定点。
func ExampleGetQuaternionInt16FromPacket() {
	// 模拟一帧 DMP 包（仅前 16 字节用于四元数；实际应从 GetFIFOPacket 取得）
	packet := make([]byte, DMP_PACKET_SIZE)
	// 示例：W=16384(1.0), X=0, Y=0, Z=0 -> 无旋转
	packet[0], packet[1] = 0x40, 0x00 // W 大端 0x4000 = 16384
	packet[4], packet[5] = 0x00, 0x00
	packet[8], packet[9] = 0x00, 0x00
	packet[12], packet[13] = 0x00, 0x00

	w, x, y, z := GetQuaternionInt16FromPacket(packet)
	fmt.Printf("W=%d X=%d Y=%d Z=%d (Q30, 真实值=val/%d)\n", w, x, y, z, QUAT_SCALE)
	// output: W=16384 X=0 Y=0 Z=0 (Q30, 真实值=val/16384)
}

// ExampleYawCentiDegFromQuat 演示如何从 int16 四元数计算偏航角（0.01° 单位）。
// 适用于无浮点 MCU，全程 int32。
func ExampleYawCentiDegFromQuat() {
	// 无旋转：W=16384, X=0, Y=0, Z=0 -> yaw 应为 0
	yaw := YawCentiDegFromQuat(16384, 0, 0, 0)
	fmt.Printf("无旋转 yaw = %d (0.01°)\n", yaw)

	// 绕 Z 轴转 90° 时，四元数约 (qw,qx,qy,qz) = (0.707,0,0,0.707) -> Q30 约 (11585,0,0,11585)
	yaw90 := YawCentiDegFromQuat(11585, 0, 0, 11585)
	fmt.Printf("约 90° 旋转 yaw = %d (0.01°)\n", yaw90)
	// 输出约为 9000 左右（90.00°）
}

// 以下为在 STM32F103 上使用的完整调用流程示例（需在 main 中配合 I2C 与 UART）：
//
//	import (
//	    "time"
//	    "machine"
//	    "github.com/your-repo/sensor/mpu6050dmp"
//	)
//
//	func main() {
//	    machine.I2C1.Configure(machine.I2CConfig{Frequency: 400_000, SDA: machine.PB7, SCL: machine.PB6})
//	    dmp := mpu6050dmp.New(machine.I2C1, mpu6050dmp.DEFAULT_I2_C_ADDRESS)
//	    if err := dmp.Configure(); err != nil { ... }  // 加载固件、使能 DMP
//
//	    for {
//	        ok, _ := dmp.PacketAvailable()
//	        if !ok { time.Sleep(time.Millisecond); continue }
//	        if ok, _ = dmp.GetFIFOPacket(); !ok { continue }
//	        w, x, y, z := dmp.GetQuaternionInt16()
//	        yawCentiDeg := mpu6050dmp.YawCentiDegFromQuat(w, x, y, z)  // -18000~18000 表示 -180.00°~180.00°
//	        // 使用 yawCentiDeg 做控制或显示
//	        time.Sleep(20 * time.Millisecond)
//	    }
//	}
