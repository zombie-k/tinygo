package sonar

// DistanceFromPulseUs 将 Echo 高电平脉宽（µs）换算为单程距离（mm），全程纯 32 位运算（零 64 位软除法）。
// 声速按 343 m/s 计算：mm = pulseUs * 343 / 2000（含往返 /2）。
func DistanceFromPulseUs(pulseUs uint32) int32 {
	// pulseUs <= 10,000,000 (10s) 时 pulseUs*343 <= 3.43e9 < MaxUint32，直接 32 位乘除零溢出。
	if pulseUs <= 10_000_000 {
		return int32((pulseUs * 343) / 2000)
	}
	return int32((pulseUs / 1000) * 343 / 2)
}

// DistanceFromPulseNs 将 Echo 高电平脉宽（ns）换算为单程距离（mm），全程纯 32 位运算（零 64 位软除法）。
// 2,000,000 = 128 × 15625；对 <=1s 的脉宽先右移 7 位再乘 343 除 15625，精度优于 0.03 mm。
func DistanceFromPulseNs(pulseNs uint32) int32 {
	if pulseNs <= 1_000_000_000 {
		return int32(((pulseNs >> 7) * 343) / 15625)
	}
	return DistanceFromPulseUs(pulseNs / 1000)
}
