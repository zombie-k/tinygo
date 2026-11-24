package ultrasonic

// DistanceFromPulseNs 把 Echo 高电平脉宽（ns）换成单程距离（mm）。
// 声速约 343 m/s：mm = pulseNs * 1715 / 1e7（含往返 /2）。主机可单测。
func DistanceFromPulseNs(pulseNs uint32) int32 {
	return int32(int64(pulseNs) * 1715 / 10_000_000)
}
