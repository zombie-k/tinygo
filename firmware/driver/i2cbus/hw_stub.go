//go:build !stm32 || !stm32f103

package i2cbus

var testWaitIdleHook func() bool

func waitHardwareIdle() bool {
	if testWaitIdleHook != nil {
		return testWaitIdleHook()
	}
	return true
}
