// 四元数相关单元测试与示例（无需硬件）
//
// 这些测试只依赖整数运算，可在主机上用 `go test` 直接运行，不需要连接
// MPU6050 或开发板；主要用来锁定与 DMP 兼容的定点格式及基本姿态结果。

package mpu6050

import (
	"fmt"
	"testing"
)

// TestQuatScale 校验四元数定点缩放常量。
// DMP 内部为 32 位 Q30，输出 int16 时右移 16 位，故 1.0 = 2^14 = 16384。
// 该值一旦改变，GetQuaternionInt16/YawCentiDegFromQuat 与 DMP 的兼容性即被破坏，
// 因此用测试固定下来。
func TestQuatScale(t *testing.T) {
	if QuatScale != 16384 {
		t.Fatalf("QuatScale want 16384 got %d", QuatScale)
	}
}

// ExampleYawCentiDegFromQuat 演示单位四元数（无旋转）的偏航角应为 0。
// W=QuatScale 表示 q=(1,0,0,0)，此时公式分子为 0、分母为正，atan2 返回 0。
// 末尾的 output 注释是 Go 可测试示例的一部分，运行 go test 时会自动核对。
func ExampleYawCentiDegFromQuat() {
	// 无旋转：W=16384, X=0, Y=0, Z=0 -> yaw = 0
	yaw := YawCentiDegFromQuat(16384, 0, 0, 0)
	fmt.Printf("无旋转 yaw = %d (0.01°)\n", yaw)
	// output: 无旋转 yaw = 0 (0.01°)
}
