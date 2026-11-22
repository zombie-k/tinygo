package car

import "github.com/zombie-k/tinygo/pkg/pid"

/*
================================================================================
模式与输出速查（先看这里）
================================================================================
模式       编号  触发（PS2/协议）       油门                     转向
Manual      0    L1 / SetMode(0)        stickY × level / 100     stickX × Gain / 100
Tracker     1    L2 / SetMode(1)        level                    PID(err)/1000，动态限幅
Auto        2    Square / SetMode(2)    level                    避障状态机（仅 akeman）
Link        3    SetMode(3)             UART SetDrive/SetWheel   同左
--------------------------------------------------------------------------------
统一约定：throttle -100..100（前正）；turn -100..100（右正）；
level 只缩放一次；转向不随 level 缩小（SteeringGainPct 独立）；
ObstacleThrottleCap 只限制前进，不影响倒车。
================================================================================
*/

// ===========================================================================
// 运行模式
// ===========================================================================

// Mode 是固件运行模式。
// ModeManual 为手柄手动；ModeTracker 为循迹；ModeAuto 为自主（含避障）；
// ModeLink 为上位机链路控制。
type Mode uint8

// 运行模式常量。数值显式写出并保持固定，以便与上位机/串口协议一一对应，
// 不要随意重排。
const (
	ModeManual  Mode = 0
	ModeTracker Mode = 1
	ModeAuto    Mode = 2
	ModeLink    Mode = 3
)

// ===========================================================================
// 各模式的输出计算
// ===========================================================================

// ManualConfig 是手动模式的缩放参数。
type ManualConfig struct {
	// Level 是油门缩放百分比 0..100，在 ManualOutput 中只应用一次。
	Level int16
	// SteeringGainPct 是转向增益百分比，作用于摇杆 X 轴，与 Level 独立。
	SteeringGainPct int16
	// ObstacleThrottleCap 是检测到障碍时的前进油门上限，<=0 表示不限。
	ObstacleThrottleCap int16
}

// ManualOutput 计算手动模式的油门与转向。level 只在这里缩放一次。
//
//   - 油门 = stickY*level/100，再 Clamp100：level 是全局速度档位；
//   - 转向 = stickX*SteeringGainPct/100，再 Clamp100：转向不乘 level，
//     低速时仍保留完整的转向权限，避免“慢到打不动方向”；
//   - 障碍限速只作用于前进：仅当 obstacle=true、上限为正且当前油门
//     大于上限时，把油门压到 ObstacleThrottleCap。倒车（油门为负）
//     不受影响，保证被障碍逼近时仍能后退脱困。
//
// level 先夹紧到 0..100，防止配置越界放大油门；转向增益不做夹紧，
// 最终由 Clamp100 兜底。
func ManualOutput(stickY, stickX int16, obstacle bool, cfg ManualConfig) (throttle, turn int16) {
	level := cfg.Level
	if level < 0 {
		level = 0
	}
	if level > 100 {
		level = 100
	}
	throttle = Clamp100(int32(stickY) * int32(level) / 100)
	turn = Clamp100(int32(stickX) * int32(cfg.SteeringGainPct) / 100)
	if obstacle && cfg.ObstacleThrottleCap > 0 && throttle > cfg.ObstacleThrottleCap {
		throttle = cfg.ObstacleThrottleCap
	}
	return throttle, turn
}

// TrackerOutput 返回循迹模式的油门与转向。
// 油门直接取速度等级 level（夹紧到 -100..100）；转向交给 TrackerTurn，
// level 同时参与其动态限幅，因此“档位”既决定车速也决定转向权限。
func TrackerOutput(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) (throttle, turn int16) {
	return Clamp100(int32(level)), TrackerTurn(err, level, ctrl, cfg)
}

// LinkOutput 对 Link 模式下发值做限幅，防止上位机越界值直接进入电机。
func LinkOutput(throttle, turn int16) (int16, int16) {
	return Clamp100(int32(throttle)), Clamp100(int32(turn))
}
