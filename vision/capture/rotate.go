package capture

import "fmt"

// NormalizeRotateDeg 将画面顺时针旋转角度归一化到 {0, 90, 180, 270}；
// 支持负角度（如 -90 → 270、-180 → 180），非 90° 倍数返回错误。
func NormalizeRotateDeg(deg int) (int, error) {
	if deg%90 != 0 {
		return 0, fmt.Errorf("capture: unsupported rotate=%d (want 0, 90, 180, or 270)", deg)
	}
	norm := ((deg % 360) + 360) % 360
	return norm, nil
}
