// Package tracking 读取 5 路循迹传感器，输出黑线相对车身中心的偏差。
//
// 统一约定：
//   - Pins[i]=true 表示第 i 路压线（硬件上为低电平，驱动内部已归一化）；
//   - 下标 0..4 从左到右，权重 +200/+100/0/-100/-200；
//   - Error 正=线偏左（需左转），负=线偏右（需右转）；全白=0；
//   - Mask 的 bit0..bit4 与 Pins 一一对应。
package tracking

// Reading 是一次循迹采样结果。
type Reading struct {
	Error  int32   // 加权质心误差，约 -200..200
	Mask   uint16  // bit0..bit4 对应 5 路，1=压线
	Pins   [5]bool // 每路是否压线
	Active int     // 压线路数
}

// Sensor 是循迹传感器接口。
type Sensor interface {
	Read() Reading
}
