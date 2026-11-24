// 四元数相关单元测试与示例（无需硬件）

package mpu6050

import (
	"fmt"
	"testing"
)

func TestQuatScale(t *testing.T) {
	if QUAT_SCALE != 16384 {
		t.Fatalf("QUAT_SCALE want 16384 got %d", QUAT_SCALE)
	}
}

func ExampleYawCentiDegFromQuat() {
	// 无旋转：W=16384, X=0, Y=0, Z=0 -> yaw = 0
	yaw := YawCentiDegFromQuat(16384, 0, 0, 0)
	fmt.Printf("无旋转 yaw = %d (0.01°)\n", yaw)
	// output: 无旋转 yaw = 0 (0.01°)
}
