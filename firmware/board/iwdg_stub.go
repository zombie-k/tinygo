//go:build !(stm32 && stm32f103)

package board

// EnableWatchdog 在非 STM32F103 目标上为空操作，保证主机单测可编译。
func EnableWatchdog(timeoutMs uint32) {}

// FeedWatchdog 在非 STM32F103 目标上为空操作。
func FeedWatchdog() {}

// TakeResetReason 在非 STM32F103 目标上返回占位标签。
func TakeResetReason() string { return "STUB" }
