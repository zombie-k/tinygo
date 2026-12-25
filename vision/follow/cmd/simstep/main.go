// Command simstep 是面向外部仿真器（vision/sim）的单一真相源步进桥接 CLI：
// 通过 stdin/stdout NDJSON 接收每帧检测框、可选传感器反馈与 JSON patch，
// 直接调用生产控制律 vision/follow.Tracker.UpdateWithSensors，彻底消除 45 字段 paramOverride 与跨语言漂移。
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

type stepReq struct {
	NowMs     int64                  `json:"now_ms"`
	Reset     bool                   `json:"reset,omitempty"`
	SetPitch  *int                   `json:"set_pitch,omitempty"`
	SetYaw    *int                   `json:"set_yaw,omitempty"`
	TrackMode *string                `json:"track_mode,omitempty"`
	Params    json.RawMessage        `json:"params,omitempty"` // 直接 JSON patch 覆盖 follow.Params
	Boxes     []follow.Box           `json:"boxes"`
	Sensors   *follow.SensorFeedback `json:"sensors,omitempty"`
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
		paramsChanged := false
		if len(req.Params) > 0 && string(req.Params) != "null" {
			if err := json.Unmarshal(req.Params, &p); err != nil {
				fmt.Fprintf(os.Stderr, "simstep: invalid params patch: %v\n", err)
				continue
			}
			paramsChanged = true
		}
		if req.TrackMode != nil {
			if m, err := follow.NormalizeTrackMode(*req.TrackMode); err == nil {
				p.ApplyTrackMode(m)
				paramsChanged = true
			}
		}
		if req.Reset {
			tr = follow.NewTracker(p)
		} else if paramsChanged {
			tr.UpdateParams(p)
		}
		if req.SetPitch != nil {
			tr.SetPitch(*req.SetPitch)
		}
		if req.SetYaw != nil {
			tr.SetYaw(*req.SetYaw)
		}
		var fb follow.SensorFeedback
		if req.Sensors != nil {
			fb = *req.Sensors
		}
		cmd, dec := tr.UpdateWithSensors(time.UnixMilli(req.NowMs), req.Boxes, fb)
		if err := enc.Encode(stepRsp{Cmd: cmd, Decision: dec.Sanitize()}); err != nil {
			fmt.Fprintf(os.Stderr, "simstep: encode error: %v\n", err)
			os.Exit(1)
		}
	}
	if err := sc.Err(); err != nil {
		fmt.Fprintf(os.Stderr, "simstep: read error: %v\n", err)
		os.Exit(1)
	}
}
