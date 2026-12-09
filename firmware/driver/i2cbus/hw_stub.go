//go:build !stm32 || !stm32f103

package i2cbus

// testWaitIdleHook 仅供宿主机单测注入硬件 BUSY/超时模拟（非 STM32 构建时有效）。
var testWaitIdleHook func() bool

// waitHardwareIdle 是非 STM32 宿主机环境的硬件空闲检测桩实现；默认直接返回空闲，
// 单测可通过 testWaitIdleHook 模拟硬件总线挂死并验证 busRecover 回调触发。
func waitHardwareIdle() bool {
	if testWaitIdleHook != nil {
		return testWaitIdleHook()
	}
	return true
}
