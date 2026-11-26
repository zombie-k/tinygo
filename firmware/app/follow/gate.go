package main

// GateDrive 是这套差速固件自己的 Link 前进门控，不放进 firmware/control/link.go。
// akeman、arcade、tt 共用的 updateLink 仍然只做混控。
//
// 正油门才进这道门。先看前向 IR：油门高于 IRThrottleLimit 且任一侧触发，
// 就收到限值并记障碍，然后再做差速混控。接着看超声：仍然向前、读数有效、
// 距离大于等于 0 且严格小于阈值时，左右轮都改成 0，不把剩下的转向混成原地转。
// 等于阈值仍可通行。倒车不进这道门，以便人能把车从障碍旁倒出来。
func GateDrive(throttle, turn int16, irL, irR bool, sonarMM int32, sonarValid bool, irLimit int16, obstacleMM int32) (int16, int16, bool) {
	if throttle <= 0 {
		return throttle, turn, false
	}
	obstacle := false
	if throttle > irLimit && (irL || irR) {
		throttle = irLimit
		obstacle = true
	}
	if throttle > 0 && sonarValid && sonarMM >= 0 && sonarMM < obstacleMM {
		return 0, 0, true
	}
	return throttle, turn, obstacle
}
