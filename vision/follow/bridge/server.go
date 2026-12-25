// Package bridge 提供零外部依赖的 PC 实时可视化/3D 仿真 SSE 桥接服务：
//   - GET /events  Server-Sent Events 推送（供 vision/sim/sim3d.py 及浏览器直接订阅）
//   - GET /state   最新一帧 JSON 快照
//   - GET /        状态说明或可选 HTML 页面
//
// 直接复用 vision/follow.{Command,Decision,Box} 与 detect.Box，消除所有重复 DTO 镜像结构体与手写 WebSocket 样板。
package bridge

import (
	"encoding/json"
	"fmt"
	"net"
	"net/http"
	"os"
	"sync"
	"time"

	"github.com/zombie-k/tinygo/vision/detect"
	"github.com/zombie-k/tinygo/vision/follow"
)

// FrameParams 是 3D 渲染器还原相机视锥与测距几何所需的最小参数视图。
type FrameParams struct {
	CamHeightMM    float64 `json:"cam_height_mm"`
	PersonHeightMM float64 `json:"person_height_mm"`
	TorsoCenterMM  float64 `json:"torso_center_mm"`
	VFOVDeg        float64 `json:"vfov_deg"`
	LevelPitch     int     `json:"level_pitch"`
	ForwardPitch   int     `json:"forward_pitch"`
	PitchSign      float64 `json:"pitch_sign"`
	ForwardYaw     int     `json:"forward_yaw"`
	YawSign        float64 `json:"yaw_sign"`
	YawEnabled     bool    `json:"yaw_enabled"`
	Deadzone       float64 `json:"deadzone"`
	DisagreeRatio  float64 `json:"disagree_ratio"`
}

// Frame 是经 SSE /events 推送的单帧 JSON 载荷，直接嵌入规范 follow 类型。
type Frame struct {
	TimestampMs int64           `json:"ts_ms"`
	FrameW      int             `json:"frame_w"`
	FrameH      int             `json:"frame_h"`
	FPS         float64         `json:"fps"`
	InferMs     float64         `json:"infer_ms"`
	Cmd         follow.Command  `json:"cmd"`
	Decision    follow.Decision `json:"decision"`
	Boxes       []detect.Box    `json:"boxes"`
	Params      FrameParams     `json:"params"`
}

// MakeFrame 将单帧检测框、控制指令和决策快照打包成桥接 JSON 帧（原地清洗非有限浮点）。
func MakeFrame(now time.Time, p follow.Params, boxes []follow.Box, cmd follow.Command, dec follow.Decision, fps, inferMs float64) Frame {
	outBoxes := make([]detect.Box, len(boxes))
	for i, b := range boxes {
		outBoxes[i] = detect.SanitizeBox(b)
	}
	if !cmd.YawSet {
		cmd.Yaw = p.ForwardYaw
		if cmd.Yaw == 0 {
			cmd.Yaw = 90
		}
	}
	return Frame{
		TimestampMs: now.UnixMilli(),
		FrameW:      int(p.FrameW),
		FrameH:      int(p.FrameH),
		FPS:         fps,
		InferMs:     inferMs,
		Cmd:         cmd,
		Decision:    dec.Sanitize(),
		Boxes:       outBoxes,
		Params: FrameParams{
			CamHeightMM:    p.CamHeightMM,
			PersonHeightMM: p.PersonHeightMM,
			TorsoCenterMM:  p.TorsoCenterMM,
			VFOVDeg:        p.VFOVDeg,
			LevelPitch:     p.LevelPitch,
			ForwardPitch:   p.ForwardPitch,
			PitchSign:      p.PitchSign,
			ForwardYaw:     p.ForwardYaw,
			YawSign:        p.YawSign,
			YawEnabled:     p.YawEnabled,
			Deadzone:       p.Deadzone,
			DisagreeRatio:  p.DisagreeRatio,
		},
	}
}

const maxBridgeSubs = 32

// Server 提供实时原生 SSE (/events) 与 JSON 快照 (/state) 桥接服务。
type Server struct {
	simHTMLPath string

	mu     sync.Mutex
	closed bool
	latest []byte
	subs   map[chan []byte]struct{}
	srv    *http.Server
	ln     net.Listener
}

func NewServer(simHTMLPath string) *Server {
	return &Server{
		simHTMLPath: simHTMLPath,
		subs:        make(map[chan []byte]struct{}),
	}
}

func (s *Server) Start(addr string) (string, error) {
	ln, err := net.Listen("tcp", addr)
	if err != nil {
		return "", err
	}
	mux := http.NewServeMux()
	mux.HandleFunc("/events", s.handleSSE)
	mux.HandleFunc("/state", s.handleState)
	mux.HandleFunc("/", s.handleRoot)

	s.mu.Lock()
	s.ln = ln
	s.srv = &http.Server{
		Handler:           mux,
		ReadHeaderTimeout: 5 * time.Second,
		IdleTimeout:       60 * time.Second,
	}
	srv := s.srv
	s.mu.Unlock()
	go func() {
		_ = srv.Serve(ln)
	}()
	return ln.Addr().String(), nil
}

func (s *Server) Close() error {
	s.mu.Lock()
	s.closed = true
	srv := s.srv
	for ch := range s.subs {
		delete(s.subs, ch)
		close(ch)
	}
	s.mu.Unlock()
	if srv != nil {
		return srv.Close()
	}
	return nil
}

// Publish 广播最新一帧数据；慢消费者自动丢弃旧帧，绝不阻塞主循环。
func (s *Server) Publish(frame Frame) {
	payload, err := json.Marshal(frame)
	if err != nil {
		return
	}
	s.mu.Lock()
	if s.closed {
		s.mu.Unlock()
		return
	}
	s.latest = payload
	for ch := range s.subs {
		select {
		case ch <- payload:
		default:
			select {
			case <-ch:
			default:
			}
			select {
			case ch <- payload:
			default:
			}
		}
	}
	s.mu.Unlock()
}

func (s *Server) subscribe() (chan []byte, []byte, bool) {
	ch := make(chan []byte, 2)
	s.mu.Lock()
	if s.closed || len(s.subs) >= maxBridgeSubs {
		close(ch)
		s.mu.Unlock()
		return ch, nil, false
	}
	s.subs[ch] = struct{}{}
	latest := s.latest
	s.mu.Unlock()
	return ch, latest, true
}

func (s *Server) unsubscribe(ch chan []byte) {
	s.mu.Lock()
	if _, ok := s.subs[ch]; ok {
		delete(s.subs, ch)
		close(ch)
	}
	s.mu.Unlock()
}

func setCORS(w http.ResponseWriter) {
	w.Header().Set("Access-Control-Allow-Origin", "*")
	w.Header().Set("Access-Control-Allow-Methods", "GET, OPTIONS")
	w.Header().Set("Access-Control-Allow-Headers", "Content-Type")
}

func (s *Server) handleRoot(w http.ResponseWriter, r *http.Request) {
	setCORS(w)
	if r.URL.Path != "/" {
		http.NotFound(w, r)
		return
	}
	if s.simHTMLPath != "" {
		if _, err := os.Stat(s.simHTMLPath); err == nil {
			http.ServeFile(w, r, s.simHTMLPath)
			return
		}
	}
	w.Header().Set("Content-Type", "text/plain; charset=utf-8")
	_, _ = fmt.Fprintln(w, "follow-preview SSE bridge running. Endpoints: /events (SSE), /state (JSON)")
}

func (s *Server) handleState(w http.ResponseWriter, r *http.Request) {
	setCORS(w)
	if r.Method == http.MethodOptions {
		w.WriteHeader(http.StatusNoContent)
		return
	}
	s.mu.Lock()
	latest := s.latest
	s.mu.Unlock()
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	if len(latest) == 0 {
		_, _ = w.Write([]byte("{}"))
		return
	}
	_, _ = w.Write(latest)
}

func (s *Server) handleSSE(w http.ResponseWriter, r *http.Request) {
	setCORS(w)
	flusher, ok := w.(http.Flusher)
	if !ok {
		http.Error(w, "streaming unsupported", http.StatusInternalServerError)
		return
	}
	w.Header().Set("Content-Type", "text/event-stream")
	w.Header().Set("Cache-Control", "no-cache")
	w.Header().Set("Connection", "keep-alive")

	ch, latest, okSub := s.subscribe()
	if !okSub {
		http.Error(w, "too many subscribers", http.StatusServiceUnavailable)
		return
	}
	defer s.unsubscribe(ch)

	if len(latest) > 0 {
		if _, err := fmt.Fprintf(w, "data: %s\n\n", latest); err != nil {
			return
		}
		flusher.Flush()
	}

	ctx := r.Context()
	keepalive := time.NewTicker(2 * time.Second)
	defer keepalive.Stop()

	for {
		select {
		case <-ctx.Done():
			return
		case <-keepalive.C:
			if _, err := fmt.Fprint(w, ": ping\n\n"); err != nil {
				return
			}
			flusher.Flush()
		case payload, ok := <-ch:
			if !ok {
				return
			}
			if _, err := fmt.Fprintf(w, "data: %s\n\n", payload); err != nil {
				return
			}
			flusher.Flush()
		}
	}
}
