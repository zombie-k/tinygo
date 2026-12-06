// Package vehicle 负责树莓派与 STM32 跟随固件（firmware/app/follow）之间的串口通信适配：
//   - frames.go ：启动三帧、停机四帧、单轴俯仰帧（CMD_STEERING_ANGLE）与双轴云台原子帧（CMD_STEERING_GIMBAL）；
//   - sched.go  ：100ms 驾驶/云台续命节拍与 200ms PING 探活判定；
//   - runner.go ：独占串口协程 RunLink / RunBench、遥测掉线检测与安全停机。
//
// 本包仅由树莓派生产入口 cmd/follow 引入；PC 无串口调试工具 cmd/follow-preview 零依赖本包。
package vehicle

import (
	"time"

	"github.com/zombie-k/tinygo/vision/follow"
)

const (
	// DrivePeriod 是驾驶帧的发送周期。固件超过 500ms 没有新的驾驶帧会解除武装，
	// 100ms 一发时连续丢 4 拍（400ms）仍小于 500ms，第 5 拍必须写出去。
	DrivePeriod = 100 * time.Millisecond
	// PingPeriod 是探活帧的发送周期。它只确认线还通，不给 Link 续命。
	PingPeriod = 200 * time.Millisecond
)

// ShouldSendDrive 在周期到了，或油门、转向发生变化时发送。
// 仅云台角度变了不算驾驶变化：云台走独立舵机帧，驾驶帧按自己的周期续命。
func ShouldSendDrive(prev, next follow.Command, sinceDrive time.Duration) bool {
	if sinceDrive >= DrivePeriod {
		return true
	}
	return prev.Throttle != next.Throttle || prev.Turn != next.Turn
}

// ShouldSendGimbal 在俯仰或水平目标角任一变化时立刻发，否则按 DrivePeriod 周期补发。
// PitchSet 与 YawSet 均未置位时不发，避免把 0 度当成“回机械端点”。
func ShouldSendGimbal(prev, next follow.Command, sinceGimbal time.Duration) bool {
	if !next.PitchSet && !next.YawSet {
		return false
	}
	if prev.PitchSet != next.PitchSet || prev.YawSet != next.YawSet {
		return true
	}
	if next.PitchSet && prev.Pitch != next.Pitch {
		return true
	}
	if next.YawSet && prev.Yaw != next.Yaw {
		return true
	}
	return sinceGimbal >= DrivePeriod
}

// ShouldSendPitch 是单轴俯仰判定的语义别名，兼容既有调用与单测。
func ShouldSendPitch(prev, next follow.Command, sincePitch time.Duration) bool {
	return ShouldSendGimbal(prev, next, sincePitch)
}

// ShouldSendPing 到了探活周期就发送。返回 true 不表示链路被续命。
func ShouldSendPing(sincePing time.Duration) bool {
	return sincePing >= PingPeriod
}
