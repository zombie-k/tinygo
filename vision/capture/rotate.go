package capture

import "fmt"

// NormalizeRotateDeg 将顺时针旋转角度归一化到 {0, 90, 180, 270}，支持负角度。
func NormalizeRotateDeg(deg int) (int, error) {
	if deg%90 != 0 {
		return 0, fmt.Errorf("capture: rotate must be a multiple of 90 (0/90/180/270), got %d", deg)
	}
	return ((deg % 360) + 360) % 360, nil
}
