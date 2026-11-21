// Package mpudmp 是 MPU6050 **官方 DMP 固件**（InvenSense MotionApps v2.0）的 TinyGo 封装。
//
// 固件镜像来自 jrowberg/i2cdevlib 的 MPU6050_6Axis_MotionApps20（已把配置烘焙进 dmpMemory）。
// 每次上电由 Configure() 写入芯片内部易失 DMP 存储器，片上融合后经 FIFO 吐出 42 字节包：
// 四元数 + 陀螺 + 加速度。
//
// 与 sensor/mpu6050（主机侧陀螺积分）的差异见 README。
//
// # 最小用法
//
//	dmp := mpudmp.New(machine.I2C1)
//	if err := dmp.Configure(); err != nil { … } // 约 1s，加载固件
//	dmp.ResetYaw()
//	for {
//	    if ok, _ := dmp.Update(); ok {
//	        yaw := dmp.GetYawCentiDeg()     // 0.01°
//	        p, r := dmp.GetPitchRollCentiDeg()
//	    }
//	}
//
// I2C 访问经 i2cbus.RunControl，可与 OLED DMA / 舵机共存。
package mpudmp
