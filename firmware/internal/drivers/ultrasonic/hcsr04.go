package ultrasonic

import (
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"machine"
	"sync/atomic"
)

var (
	startCycle uint32 // 上升沿的周期数
	lastPulse  uint32
	hasNewData uint32
)

var (
	trigger = machine.PB12
	echo    = machine.PB13
)

func Register(_trigger, _echo machine.Pin) {
	trigger = _trigger
	echo = _echo

	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})

	if dwt.IsEnabled() {
		echo.SetInterrupt(machine.PinToggle, echoISP)
	}
}

func echoISP(pin machine.Pin) {
	now := dwt.Get()
	if pin.Get() {
		// [上升沿] Echo 变高，开始计时
		startCycle = now
	} else {
		// [下降沿] Echo 变低，结束计时
		// 只有在已经开始计时的情况下才计算
		if startCycle != 0 {
			diff := now - startCycle
			if diff > 500 {
				atomic.StoreUint32(&lastPulse, diff)
				atomic.StoreUint32(&hasNewData, 1)
			}
			startCycle = 0
		}
	}
}

func GetDistance() int32 {
	if !dwt.IsEnabled() {
		return -1
	}

	if atomic.SwapUint32(&hasNewData, 0) == 1 {
		pulseCycles := atomic.LoadUint32(&lastPulse)
		pulseNs := dwt.CyclesToNanos(pulseCycles)
		// 3. 计算距离
		// 声速 ~ 343m/s = 343,000 mm/s = 0.000343 mm/ns
		// 距离 = (脉宽ns * 0.000343) / 2
		// 距离 = 脉宽ns * 0.0001715
		// 整数运算: (pulseNs * 1715) / 10,000,000

		return int32(int64(pulseNs) * 1715 / 10_000_000)
	}
	return -1
}

func Trigger() {
	if !dwt.IsEnabled() {
		return
	}

	startCycle = 0

	trigger.Low()
	dwt.DelayNs(2000)
	trigger.High()
	dwt.DelayNs(10000)
	trigger.Low()
}
