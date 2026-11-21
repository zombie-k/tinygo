// Package mpu6050 是本车用的标准 MPU6050 封装。
//
// 底层寄存器读写委托 tinygo.org/x/drivers/mpu6050；本包补齐：
//
//   - 开机静止陀螺零偏校准
//   - 选定轴角速度积分 → 相对偏航角（yaw）
//   - 死区抑制微漂
//   - 读 I2C 经 i2cbus.RunControl（控制优先于 OLED DMA）
//
// # 典型用法（AkeMan）
//
//	mpu := mpu6050.New(machine.I2C1)
//	if err := mpu.Configure(); err != nil { … }
//	// 车平放静止：按重力自动选偏航轴（竖装常为 X/Y，平放为 Z）
//	axis, _, _, _ := mpu.AutoSetYawAxis()
//	_ = axis
//	// 方向反了：mpu.SetYawAxis(mpu.YawAxis(), -1)
//	if err := mpu.Calibrate(); err != nil { … }
//	// 主循环 50~100ms：
//	yawDeg, ax, ay, az, gx, gy, gz := mpu.Update()
//	centi := mpu.GetYawCentiDeg() // 9000 = 90.00°
//
// # 单位
//
//	加速度：Update 返回 mg；底层 ReadAcceleration 为 µg
//	角速度：Update 返回 °/s；底层/校准为 µ°/s
//	偏航：GetYawDegrees 为度；GetYawCentiDeg 为 0.01°
//
// 本包只做相对偏航，不是磁力计航向。
package mpu6050
