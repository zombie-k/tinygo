package sonar

/*
================================================================================
HC-SR04 距离换算（纯逻辑）
================================================================================
声速取 343m/s = 343,000mm/s；ECHO 高电平宽度是往返时间：
    distance_mm = 343000 × (width_ns × 1e-9) / 2
                = width_ns × 1715 / 10,000,000
示例：width=1,000,000ns → 171.5 → 171mm。
使用 int64 中间量：4m 回波约 23.3ms，23.3e6×1715≈4.0e10，超出 uint32。
================================================================================
*/

// PulseNanosToMM 把 ECHO 高电平宽度（纳秒）换算为毫米。
func PulseNanosToMM(widthNs int64) int32 {
	if widthNs <= 0 {
		return 0
	}
	return int32(widthNs * 1715 / 10_000_000)
}

// Median3 返回三个距离的中位数，用于抑制偶发回波噪声。
func Median3(a, b, c int32) int32 {
	if a > b {
		a, b = b, a
	}
	if b > c {
		b, c = c, b
	}
	if a > b {
		a, b = b, a
	}
	return b
}

// ValidMM 判断距离是否有效：>0 且不超过 4000mm。
// 不强制 20mm 下限，避免贴脸障碍被误判为“无数据”而继续前进。
func ValidMM(mm int32) bool {
	return mm > 0 && mm <= 4000
}
