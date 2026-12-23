// Command simstep 是面向外部仿真器（Python / HTML）的单一真相源步进桥接 CLI：
// 通过 stdin/stdout NDJSON 接收每帧检测框与可选实时参数，直接调用生产控制律
// vision/follow.Tracker.UpdateDebug 并输出完整 Command + Decision，彻底消除异构语言手工镜像控制律的漂移。
package main

import (
	"bufio"
	"encoding/json"
	"flag"
	"fmt"
	"os"
	"time"

	"github.com/zombie-k/tinygo/vision/follow"
)

// paramOverride 允许仿真器在每一步按需覆盖部分 follow.Params 字段（指针 nil 表示沿用当前值）。
type paramOverride struct {
	FrameW                 *float64 `json:"frame_w,omitempty"`                    // 画幅宽度（像素）
	FrameH                 *float64 `json:"frame_h,omitempty"`                    // 画幅高度（像素）
	MinScore               *float64 `json:"min_score,omitempty"`                  // 最低有效检测框置信度 [0,1]
	MinHeightRatio         *float64 `json:"min_height_ratio,omitempty"`           // 最低有效目标框高占比 h/FrameH
	Deadzone               *float64 `json:"deadzone,omitempty"`                   // 水平归一化死区半宽
	VertDeadzone           *float64 `json:"vert_deadzone,omitempty"`              // 垂直归一化死区半宽
	TurnGain               *float64 `json:"turn_gain,omitempty"`                  // 底盘转向比例增益 Kp
	TurnKd                 *float64 `json:"turn_kd,omitempty"`                    // 底盘转向连续时间微分阻尼 Kd（刻度·秒）
	MaxTurn                *int8    `json:"max_turn,omitempty"`                   // 最大底盘转向指令幅值 [0,100]
	MaxSpotTurn            *int8    `json:"max_spot_turn,omitempty"`              // 零油门原地转向幅值上限 [0,100]
	FarHeightRatio         *float64 `json:"far_height_ratio,omitempty"`           // 满油门追随对应的远距框高占比
	CloseHeightRatio       *float64 `json:"close_height_ratio,omitempty"`         // 停稳对应的近距框高占比
	StopDistMM             *float64 `json:"stop_dist_mm,omitempty"`               // 物理停距（mm，<=0 回退框高比）
	CruiseDistMM           *float64 `json:"cruise_dist_mm,omitempty"`             // 物理满油门巡航距（mm）
	TorsoWidthMM           *float64 `json:"torso_width_mm,omitempty"`             // 无关键点行人裁切宽代理参考值（mm）
	MaxThrottle            *int8    `json:"max_throttle,omitempty"`               // 最大前进油门幅值 [0,100]
	MinMoveThrottle        *int8    `json:"min_move_throttle,omitempty"`          // 起步油门下限 [0,100]
	ThrottleMaxAccelPerSec *float64 `json:"throttle_max_accel_per_sec,omitempty"` // 油门加速斜率（刻度/秒）
	ChassisYawGain         *float64 `json:"chassis_yaw_gain,omitempty"`           // 串级外环偏角转向增益
	ChassisTurnOnlyYawDeg  *float64 `json:"chassis_turn_only_yaw_deg,omitempty"`  // 串级外环零油门原地转阈值（度）
	PitchGain              *float64 `json:"pitch_gain,omitempty"`                 // 云台俯仰比例增益
	PitchKd                *float64 `json:"pitch_kd,omitempty"`                   // 云台俯仰微分阻尼 Kd（°）
	PitchStep              *int     `json:"pitch_step,omitempty"`                 // 单拍俯仰最大步进角（度）
	PitchMaxDegPerSec      *float64 `json:"pitch_max_deg_per_sec,omitempty"`      // 帧率无关的俯仰最大角速度（°/s）
	PitchMin               *int     `json:"pitch_min,omitempty"`                  // 俯仰舵机软下限（度）
	PitchMax               *int     `json:"pitch_max,omitempty"`                  // 俯仰舵机软上限（度）
	PitchLevel             *int     `json:"pitch_level,omitempty"`                // 镜头水平参考角（仅覆盖 LevelPitch）
	ForwardPitch           *int     `json:"forward_pitch,omitempty"`              // 前视默认俯仰角（仅覆盖 ForwardPitch）
	PitchSign              *int     `json:"pitch_sign,omitempty"`                 // 俯仰方向极性（+1 角度变大为低头，-1 反向）
	CamHeightMM            *float64 `json:"cam_height_mm,omitempty"`              // 摄像头离地高度（mm）
	PersonHeightMM         *float64 `json:"person_height_mm,omitempty"`           // 目标参考身高（mm）
	TorsoCenterMM          *float64 `json:"torso_center_mm,omitempty"`            // 目标框中心离地高度（mm）
	VFOVDeg                *float64 `json:"vfov_deg,omitempty"`                   // 相机垂直视场角（度）
	DisagreeRatio          *float64 `json:"disagree_ratio,omitempty"`             // 双估距相对误差否决阈值
	MinPitchDeg            *float64 `json:"min_pitch_deg,omitempty"`              // 启用三角估距所需的最小低头偏角（度）
	HoldMs                 *float64 `json:"hold_ms,omitempty"`                    // 目标丢失后油门/转向保持时长（ms）
	PitchHoldMs            *float64 `json:"pitch_hold_ms,omitempty"`              // 目标丢失后云台开始回中前的等待时长（ms）
	ReacquireMs            *float64 `json:"reacquire_ms,omitempty"`               // 丢目标后云台定向重捕保持时长（ms）
	ReacquireTurn          *bool    `json:"reacquire_turn,omitempty"`             // REACQUIRE 期间是否允许车体限幅原地转向
	GesturePause           *bool    `json:"gesture_pause,omitempty"`              // 是否启用 17 点举手暂停手势
	ScanIntervalMs         *float64 `json:"scan_interval_ms,omitempty"`           // 定时扫描间隔（ms）
	ScanHalfRangeDeg       *int     `json:"scan_half_range_deg,omitempty"`        // 定时扫描单侧幅度（度）
	ScanDegPerSec          *float64 `json:"scan_deg_per_sec,omitempty"`           // 定时扫描角速度（°/s）
	ScanDwellMs            *float64 `json:"scan_dwell_ms,omitempty"`              // 定时扫描端点停顿时长（ms）
	TrackMode              *string  `json:"track_mode,omitempty"`                 // 协同模式覆盖：chassis / gimbal / cascade
}

func setIf[T any](dst, src *T) {
	if src != nil {
		*dst = *src
	}
}

// applyOverrides 将非 nil 的 paramOverride 字段热更新到基础 follow.Params 并返回副本。
func applyOverrides(p follow.Params, ov *paramOverride) follow.Params {
	if ov == nil {
		return p
	}
	setIf(&p.FrameW, ov.FrameW)
	setIf(&p.FrameH, ov.FrameH)
	setIf(&p.MinScore, ov.MinScore)
	setIf(&p.MinHeight, ov.MinHeightRatio)
	setIf(&p.Deadzone, ov.Deadzone)
	setIf(&p.VertDeadzone, ov.VertDeadzone)
	setIf(&p.TurnGain, ov.TurnGain)
	setIf(&p.TurnKd, ov.TurnKd)
	setIf(&p.MaxTurn, ov.MaxTurn)
	setIf(&p.MaxSpotTurn, ov.MaxSpotTurn)
	setIf(&p.FarHeight, ov.FarHeightRatio)
	setIf(&p.NearHeight, ov.CloseHeightRatio)
	setIf(&p.StopDistMM, ov.StopDistMM)
	setIf(&p.CruiseDistMM, ov.CruiseDistMM)
	setIf(&p.TorsoWidthMM, ov.TorsoWidthMM)
	setIf(&p.MaxThrottle, ov.MaxThrottle)
	setIf(&p.MinMoveThrottle, ov.MinMoveThrottle)
	setIf(&p.ThrottleMaxAccelPerSec, ov.ThrottleMaxAccelPerSec)
	setIf(&p.ChassisYawGain, ov.ChassisYawGain)
	setIf(&p.ChassisTurnOnlyYawDeg, ov.ChassisTurnOnlyYawDeg)
	setIf(&p.PitchGain, ov.PitchGain)
	setIf(&p.PitchKd, ov.PitchKd)
	setIf(&p.PitchStep, ov.PitchStep)
	setIf(&p.PitchMaxDegPerSec, ov.PitchMaxDegPerSec)
	setIf(&p.MinPitch, ov.PitchMin)
	setIf(&p.MaxPitch, ov.PitchMax)
	if ov.PitchLevel != nil {
		p.LevelPitch = *ov.PitchLevel
		if ov.ForwardPitch == nil {
			p.ForwardPitch = *ov.PitchLevel
		}
	}
	setIf(&p.ForwardPitch, ov.ForwardPitch)
	if ov.PitchSign != nil {
		p.PitchSign = float64(*ov.PitchSign)
	}
	setIf(&p.CamHeightMM, ov.CamHeightMM)
	setIf(&p.PersonHeightMM, ov.PersonHeightMM)
	setIf(&p.TorsoCenterMM, ov.TorsoCenterMM)
	setIf(&p.VFOVDeg, ov.VFOVDeg)
	setIf(&p.DisagreeRatio, ov.DisagreeRatio)
	setIf(&p.MinPitchDeg, ov.MinPitchDeg)
	if ov.HoldMs != nil {
		p.LostAfter = time.Duration(*ov.HoldMs * float64(time.Millisecond))
	}
	if ov.PitchHoldMs != nil {
		p.PitchHold = time.Duration(*ov.PitchHoldMs * float64(time.Millisecond))
	}
	if ov.ReacquireMs != nil {
		p.ReacquireDuration = time.Duration(*ov.ReacquireMs * float64(time.Millisecond))
	}
	setIf(&p.ReacquireTurnEnabled, ov.ReacquireTurn)
	setIf(&p.GesturePauseEnabled, ov.GesturePause)
	if ov.ScanIntervalMs != nil {
		p.ScanInterval = time.Duration(*ov.ScanIntervalMs * float64(time.Millisecond))
	}
	setIf(&p.ScanHalfRangeDeg, ov.ScanHalfRangeDeg)
	setIf(&p.ScanDegPerSec, ov.ScanDegPerSec)
	if ov.ScanDwellMs != nil {
		p.ScanDwell = time.Duration(*ov.ScanDwellMs * float64(time.Millisecond))
	}
	if ov.TrackMode != nil {
		if m, err := follow.NormalizeTrackMode(*ov.TrackMode); err == nil {
			p.ApplyTrackMode(m)
		}
	}
	return p
}

// stepReq 是仿真器经 stdin 写入的单行 NDJSON 步进请求。
type stepReq struct {
	NowMs    int64                  `json:"now_ms"`              // 仿真虚拟时间戳（ms，单调递增）
	Reset    bool                   `json:"reset,omitempty"`     // true 时先用最新参数重建 Tracker，清除滤波与锁存状态
	SetPitch *int                   `json:"set_pitch,omitempty"` // 可选：强制设定当前云台俯仰角（用于单测或场景重置）
	Params   *paramOverride         `json:"params,omitempty"`    // 可选：本拍热更新的控制律参数
	Boxes    []follow.Box           `json:"boxes"`               // 本拍仿真相机投影得到的检测框列表
	Sensors  *follow.SensorFeedback `json:"sensors,omitempty"`   // 可选：下位机超声/IR/转向模式遥测反馈
}

// stepRsp 是 simstep 经 stdout 返回的单行 NDJSON 步进响应。
type stepRsp struct {
	Cmd      follow.Command  `json:"cmd"`      // 生产控制律输出的控制指令
	Decision follow.Decision `json:"decision"` // 生产控制律内部诊断快照（含预测框与 P/D 分量）
}

func main() {
	frameW := flag.Float64("w", 640, "frame width")
	frameH := flag.Float64("h", 480, "frame height")
	modeFlag := flag.String("track-mode", "chassis", "track mode: chassis / gimbal / cascade")
	flag.Parse()

	mode, err := follow.NormalizeTrackMode(*modeFlag)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
	p := follow.DefaultParams(*frameW, *frameH)
	p.ApplyTrackMode(mode)
	tr := follow.NewTracker(p)

	sc := bufio.NewScanner(os.Stdin)
	sc.Buffer(make([]byte, 64*1024), 1024*1024)
	enc := json.NewEncoder(os.Stdout)

	for sc.Scan() {
		line := sc.Bytes()
		if len(line) == 0 {
			continue
		}
		var req stepReq
		if err := json.Unmarshal(line, &req); err != nil {
			fmt.Fprintf(os.Stderr, "simstep: invalid json: %v\n", err)
			continue
		}
		if req.Params != nil {
			p = applyOverrides(p, req.Params)
			if !req.Reset {
				tr.UpdateParams(p)
			}
		}
		if req.Reset {
			tr = follow.NewTracker(p)
		}
		if req.SetPitch != nil {
			tr.SetPitch(*req.SetPitch)
		}
		var cmd follow.Command
		var dec follow.Decision
		if req.Sensors != nil {
			cmd, dec = tr.UpdateWithSensors(time.UnixMilli(req.NowMs), req.Boxes, *req.Sensors)
		} else {
			cmd, dec = tr.UpdateDebug(time.UnixMilli(req.NowMs), req.Boxes)
		}
		if err := enc.Encode(stepRsp{Cmd: cmd, Decision: dec}); err != nil {
			fmt.Fprintf(os.Stderr, "simstep: encode error: %v\n", err)
			os.Exit(1)
		}
	}
	if err := sc.Err(); err != nil {
		fmt.Fprintf(os.Stderr, "simstep: read error: %v\n", err)
		os.Exit(1)
	}
}
