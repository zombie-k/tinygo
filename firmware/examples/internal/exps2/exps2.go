//go:build tinygo

// Package exps2 提供 firmware/examples 共用的 PS2 手柄握手重试与摇杆映射辅助。
// 刻意不依赖 driver/oled，保持低耦合。
package exps2

import (
	"time"

	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
)

// Connect 按指定次数、间隔与震动开关重试 ConfigGamepad(false, rumble)。
// onTry 在每次尝试前调用（可为 nil），onErr 在单次失败后、休眠前调用（可为 nil）。
// 返回最后一次错误码与是否握手成功。
func Connect(pad *ps2.PlayStation, tries int, interval time.Duration, rumble bool, onTry func(try int), onErr func(try, errCode int)) (lastErr int, ok bool) {
	for try := 0; try < tries; try++ {
		if onTry != nil {
			onTry(try)
		}
		lastErr = pad.ConfigGamepad(false, rumble)
		if lastErr == 0 {
			return 0, true
		}
		if onErr != nil {
			onErr(try, lastErr)
		}
		time.Sleep(interval)
	}
	return lastErr, false
}

// Deadzone 把绝对值小于 dz 的摇杆值归零。
func Deadzone(v, dz int16) int16 {
	if v > -dz && v < dz {
		return 0
	}
	return v
}

// LeftDrive 读取十字键 ↑↓ 油门、←→ 转向；该轴未按时回落左摇杆 LY/LX。
func LeftDrive(pad *ps2.PlayStation, levelPct, dz int16) (throttle, turn int16) {
	if pad.Down(ps2.PSB_PAD_UP) {
		throttle = levelPct
	} else if pad.Down(ps2.PSB_PAD_DOWN) {
		throttle = -levelPct
	} else {
		ly := Deadzone(-pad.GetStick(ps2.PSS_LY), dz)
		throttle = control.Clamp100(int32(ly) * int32(levelPct) / 90)
	}
	if pad.Down(ps2.PSB_PAD_LEFT) {
		turn = -levelPct
	} else if pad.Down(ps2.PSB_PAD_RIGHT) {
		turn = levelPct
	} else {
		lx := Deadzone(pad.GetStick(ps2.PSS_LX), dz)
		turn = control.Clamp100(int32(lx) * int32(levelPct) / 90)
	}
	return
}

// SonarAngleFromStick 把摇杆 [-100,100] 映射到云台角度 [0,180]（0→90°）。
func SonarAngleFromStick(v int16) int16 {
	angle := (int32(v) + 100) * 180 / 200
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return int16(angle)
}
