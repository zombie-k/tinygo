// Package imu 提供 IMU 接口与 MPU6050 实现。
//
// 约定：偏航角单位 0.01°（centidegree），右转为正；加速度 mg；
// 角速度 °/s。yaw 仅由陀螺积分（无磁力计），长时间会漂移。
package imu

const (
	YawAxisZ = 0 // 水平安装，绕 Z 轴偏航
	YawAxisY = 1 // 垂直安装，绕 Y 轴偏航
)

// Sample 是一次 IMU 更新结果。
type Sample struct {
	YawCentiDeg int32    // 偏航角，0.01°
	AccelMG     [3]int32 // X/Y/Z 加速度，mg
	GyroDPS     [3]int32 // X/Y/Z 角速度，°/s
	Valid       bool     // 设备是否可用
}

// Sensor 是 IMU 接口。
type Sensor interface {
	Calibrate()                        // 静止采样求陀螺零偏
	SetYawAxis(axis uint8, sign int32) // YawAxisZ/YawAxisY，方向 ±1
	Update() Sample                    // 读取并积分一次
	YawCentiDeg() int32                // 当前偏航，0.01°
	ResetYaw()                         // 偏航清零
	Healthy() bool                     // 配置/通信是否正常
}
