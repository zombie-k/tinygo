// Package sonar 提供超声波测距传感器接口与 HC-SR04 实现。
//
// Reading.Valid=false 表示“自上次 Read 后没有新的完整回波”，调用方应保留
// 上次有效值或按超时处理；不要把无效值当 0mm。
package sonar

// Reading 是一次测距结果。
type Reading struct {
	DistanceMM int32 // 距离（毫米）
	Valid      bool  // 是否有新的有效回波
}

// Sensor 是超声波测距接口。
type Sensor interface {
	Trigger()      // 触发一次测距
	Read() Reading // 取走最近一次完整回波
}
