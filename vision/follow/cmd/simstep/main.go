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

type paramOverride struct {
	FrameW            *float64 `json:"frame_w,omitempty"`
	FrameH            *float64 `json:"frame_h,omitempty"`
	MinScore          *float64 `json:"min_score,omitempty"`
	MinHeightRatio    *float64 `json:"min_height_ratio,omitempty"`
	Deadzone          *float64 `json:"deadzone,omitempty"`
	VertDeadzone      *float64 `json:"vert_deadzone,omitempty"`
	TurnGain          *float64 `json:"turn_gain,omitempty"`
	TurnKd            *float64 `json:"turn_kd,omitempty"`
	MaxTurn           *int8    `json:"max_turn,omitempty"`
	FarHeightRatio    *float64 `json:"far_height_ratio,omitempty"`
	CloseHeightRatio  *float64 `json:"close_height_ratio,omitempty"`
	MaxThrottle       *int8    `json:"max_throttle,omitempty"`
	PitchGain         *float64 `json:"pitch_gain,omitempty"`
	PitchStep         *int     `json:"pitch_step,omitempty"`
	PitchMaxDegPerSec *float64 `json:"pitch_max_deg_per_sec,omitempty"`
	PitchMin          *int     `json:"pitch_min,omitempty"`
	PitchMax          *int     `json:"pitch_max,omitempty"`
	PitchLevel        *int     `json:"pitch_level,omitempty"`
	PitchSign         *int     `json:"pitch_sign,omitempty"`
	CamHeightMM       *float64 `json:"cam_height_mm,omitempty"`
	PersonHeightMM    *float64 `json:"person_height_mm,omitempty"`
	TorsoCenterMM     *float64 `json:"torso_center_mm,omitempty"`
	VFOVDeg           *float64 `json:"vfov_deg,omitempty"`
	DisagreeRatio     *float64 `json:"disagree_ratio,omitempty"`
	MinPitchDeg       *float64 `json:"min_pitch_deg,omitempty"`
	HoldMs            *float64 `json:"hold_ms,omitempty"`
	PitchHoldMs       *float64 `json:"pitch_hold_ms,omitempty"`
	TrackMode         *string  `json:"track_mode,omitempty"`
}

func applyOverrides(p follow.Params, ov *paramOverride) follow.Params {
	if ov == nil {
		return p
	}
	if ov.FrameW != nil {
		p.FrameW = *ov.FrameW
	}
	if ov.FrameH != nil {
		p.FrameH = *ov.FrameH
	}
	if ov.MinScore != nil {
		p.MinScore = *ov.MinScore
	}
	if ov.MinHeightRatio != nil {
		p.MinHeight = *ov.MinHeightRatio
	}
	if ov.Deadzone != nil {
		p.Deadzone = *ov.Deadzone
	}
	if ov.VertDeadzone != nil {
		p.VertDeadzone = *ov.VertDeadzone
	}
	if ov.TurnGain != nil {
		p.TurnGain = *ov.TurnGain
	}
	if ov.TurnKd != nil {
		p.TurnKd = *ov.TurnKd
	}
	if ov.MaxTurn != nil {
		p.MaxTurn = *ov.MaxTurn
	}
	if ov.FarHeightRatio != nil {
		p.FarHeight = *ov.FarHeightRatio
	}
	if ov.CloseHeightRatio != nil {
		p.NearHeight = *ov.CloseHeightRatio
	}
	if ov.MaxThrottle != nil {
		p.MaxThrottle = *ov.MaxThrottle
	}
	if ov.PitchGain != nil {
		p.PitchGain = *ov.PitchGain
	}
	if ov.PitchStep != nil {
		p.PitchStep = *ov.PitchStep
	}
	if ov.PitchMaxDegPerSec != nil {
		p.PitchMaxDegPerSec = *ov.PitchMaxDegPerSec
	}
	if ov.PitchMin != nil {
		p.MinPitch = *ov.PitchMin
	}
	if ov.PitchMax != nil {
		p.MaxPitch = *ov.PitchMax
	}
	if ov.PitchLevel != nil {
		p.LevelPitch = *ov.PitchLevel
		p.ForwardPitch = *ov.PitchLevel
	}
	if ov.PitchSign != nil {
		p.PitchSign = float64(*ov.PitchSign)
	}
	if ov.CamHeightMM != nil {
		p.CamHeightMM = *ov.CamHeightMM
	}
	if ov.PersonHeightMM != nil {
		p.PersonHeightMM = *ov.PersonHeightMM
	}
	if ov.TorsoCenterMM != nil {
		p.TorsoCenterMM = *ov.TorsoCenterMM
	}
	if ov.VFOVDeg != nil {
		p.VFOVDeg = *ov.VFOVDeg
	}
	if ov.DisagreeRatio != nil {
		p.DisagreeRatio = *ov.DisagreeRatio
	}
	if ov.MinPitchDeg != nil {
		p.MinPitchDeg = *ov.MinPitchDeg
	}
	if ov.HoldMs != nil {
		p.LostAfter = time.Duration(*ov.HoldMs * float64(time.Millisecond))
	}
	if ov.PitchHoldMs != nil {
		p.PitchHold = time.Duration(*ov.PitchHoldMs * float64(time.Millisecond))
	}
	if ov.TrackMode != nil {
		if m, err := follow.NormalizeTrackMode(*ov.TrackMode); err == nil {
			p.ApplyTrackMode(m)
		}
	}
	return p
}

type stepReq struct {
	NowMs    int64          `json:"now_ms"`
	Reset    bool           `json:"reset,omitempty"`
	SetPitch *int           `json:"set_pitch,omitempty"`
	Params   *paramOverride `json:"params,omitempty"`
	Boxes    []follow.Box   `json:"boxes"`
}

type stepRsp struct {
	Cmd      follow.Command  `json:"cmd"`
	Decision follow.Decision `json:"decision"`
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
		cmd, dec := tr.UpdateDebug(time.UnixMilli(req.NowMs), req.Boxes)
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
