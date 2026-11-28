package follow

import (
	"bufio"
	"crypto/sha1"
	"encoding/base64"
	"encoding/binary"
	"encoding/json"
	"errors"
	"fmt"
	"net"
	"net/http"
	"os"
	"strings"
	"sync"
	"time"
)

// BridgeFrame 是通过实时桥接服务推送给 3D 仿真器（sim3d.html / sim3d.py）的单帧 JSON 载荷。
// 所有字段均与 vision/follow 生产控制律一一对应，便于浏览器和 Python 仿真器直接消费。
type BridgeFrame struct {
	TimestampMs int64           `json:"ts_ms"`
	FrameW      int             `json:"frame_w"`
	FrameH      int             `json:"frame_h"`
	FPS         float64         `json:"fps"`
	InferMs     float64         `json:"infer_ms"`
	Cmd         BridgeCmd       `json:"cmd"`
	Decision    BridgeDecision  `json:"decision"`
	Boxes       []BridgeBox     `json:"boxes"`
	Params      BridgeParams    `json:"params"`
}

type BridgeCmd struct {
	Throttle int8  `json:"throttle"`
	Turn     int8  `json:"turn"`
	Pitch    int   `json:"pitch"`
}

type BridgeBox struct {
	X     float64 `json:"x"`
	Y     float64 `json:"y"`
	W     float64 `json:"w"`
	H     float64 `json:"h"`
	Score float64 `json:"score"`
}

type BridgeDecision struct {
	State         string    `json:"state"`
	HasSelected   bool      `json:"has_selected"`
	SelectedIndex int       `json:"selected_index"`
	Selected      BridgeBox `json:"selected"`
	TrackLocked   bool      `json:"track_locked"`
	HorizErr      float64   `json:"horiz_err"`
	VertErr       float64   `json:"vert_err"`
	HeightRatio   float64   `json:"height_ratio"`
	BoxDistMM     float64   `json:"box_dist_mm"`
	PitchDistMM   float64   `json:"pitch_dist_mm"`
	DistDisagree  bool      `json:"dist_disagree"`
	BottomClipped bool      `json:"bottom_clipped"`
	PitchMoved    bool      `json:"pitch_moved"`
}

type BridgeParams struct {
	CamHeightMM    float64 `json:"cam_height_mm"`
	PersonHeightMM float64 `json:"person_height_mm"`
	TorsoCenterMM  float64 `json:"torso_center_mm"`
	VFOVDeg        float64 `json:"vfov_deg"`
	LevelPitch     int     `json:"level_pitch"`
	PitchSign      float64 `json:"pitch_sign"`
	Deadzone       float64 `json:"deadzone"`
	DisagreeRatio  float64 `json:"disagree_ratio"`
}

// MakeBridgeFrame 将单帧检测框、控制指令和调试决策打包成 BridgeFrame。
func MakeBridgeFrame(now time.Time, p Params, boxes []Box, cmd Command, dec Decision, fps, inferMs float64) BridgeFrame {
	outBoxes := make([]BridgeBox, len(boxes))
	for i, b := range boxes {
		outBoxes[i] = BridgeBox{X: b.X, Y: b.Y, W: b.W, H: b.H, Score: b.Score}
	}
	return BridgeFrame{
		TimestampMs: now.UnixMilli(),
		FrameW:      int(p.FrameW),
		FrameH:      int(p.FrameH),
		FPS:         fps,
		InferMs:     inferMs,
		Cmd: BridgeCmd{
			Throttle: cmd.Throttle,
			Turn:     cmd.Turn,
			Pitch:    cmd.Pitch,
		},
		Decision: BridgeDecision{
			State:         dec.State,
			HasSelected:   dec.HasSelected,
			SelectedIndex: dec.SelectedIndex,
			Selected: BridgeBox{
				X: dec.Selected.X, Y: dec.Selected.Y,
				W: dec.Selected.W, H: dec.Selected.H, Score: dec.Selected.Score,
			},
			TrackLocked:   dec.TrackLocked,
			HorizErr:      dec.HorizErr,
			VertErr:       dec.VertErr,
			HeightRatio:   dec.HeightRatio,
			BoxDistMM:     dec.BoxDistMM,
			PitchDistMM:   dec.PitchDistMM,
			DistDisagree:  dec.DistDisagree,
			BottomClipped: dec.BottomClipped,
			PitchMoved:    dec.PitchMoved,
		},
		Boxes: outBoxes,
		Params: BridgeParams{
			CamHeightMM:    p.CamHeightMM,
			PersonHeightMM: p.PersonHeightMM,
			TorsoCenterMM:  p.TorsoCenterMM,
			VFOVDeg:        p.VFOVDeg,
			LevelPitch:     p.LevelPitch,
			PitchSign:      p.PitchSign,
			Deadzone:       p.Deadzone,
			DisagreeRatio:  p.DisagreeRatio,
		},
	}
}

// BridgeServer 提供零外部依赖的实时决策桥接服务，同时支持：
//   - GET /ws      RFC 6455 WebSocket 推送（供 sim3d.html 浏览器使用）
//   - GET /events  Server-Sent Events 推送（供 sim3d.py 标准库客户端使用）
//   - GET /state   返回最新一帧 JSON 快照
//   - GET /        若存在 simHTMLPath，则直接托管 3D 仿真页面
type BridgeServer struct {
	simHTMLPath string

	mu     sync.Mutex
	latest []byte
	subs   map[chan []byte]struct{}
	srv    *http.Server
	ln     net.Listener
}

// NewBridgeServer 创建桥接服务器实例（调用 Start 开始监听）。
func NewBridgeServer(simHTMLPath string) *BridgeServer {
	return &BridgeServer{
		simHTMLPath: simHTMLPath,
		subs:        make(map[chan []byte]struct{}),
	}
}

// Start 在 addr（如 ":8765" 或 "127.0.0.1:0"）上异步启动 HTTP/WS/SSE 服务。
func (b *BridgeServer) Start(addr string) (string, error) {
	ln, err := net.Listen("tcp", addr)
	if err != nil {
		return "", err
	}
	mux := http.NewServeMux()
	mux.HandleFunc("/ws", b.handleWS)
	mux.HandleFunc("/events", b.handleSSE)
	mux.HandleFunc("/state", b.handleState)
	mux.HandleFunc("/", b.handleRoot)

	b.ln = ln
	b.srv = &http.Server{Handler: mux}
	go func() {
		_ = b.srv.Serve(ln)
	}()
	return ln.Addr().String(), nil
}

// Close 关闭监听端口与所有订阅通道。
func (b *BridgeServer) Close() error {
	b.mu.Lock()
	for ch := range b.subs {
		delete(b.subs, ch)
		close(ch)
	}
	b.mu.Unlock()
	if b.srv != nil {
		return b.srv.Close()
	}
	return nil
}

// Publish 广播最新一帧数据。慢消费者自动丢弃旧帧，永不阻塞检测主循环。
func (b *BridgeServer) Publish(frame BridgeFrame) {
	payload, err := json.Marshal(frame)
	if err != nil {
		return
	}
	b.mu.Lock()
	b.latest = payload
	for ch := range b.subs {
		select {
		case ch <- payload:
		default:
			// 丢弃积压旧帧，写入最新帧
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
	b.mu.Unlock()
}

func (b *BridgeServer) subscribe() (chan []byte, []byte) {
	ch := make(chan []byte, 2)
	b.mu.Lock()
	b.subs[ch] = struct{}{}
	latest := b.latest
	b.mu.Unlock()
	return ch, latest
}

func (b *BridgeServer) unsubscribe(ch chan []byte) {
	b.mu.Lock()
	if _, ok := b.subs[ch]; ok {
		delete(b.subs, ch)
		close(ch)
	}
	b.mu.Unlock()
}

func setCORS(w http.ResponseWriter) {
	w.Header().Set("Access-Control-Allow-Origin", "*")
	w.Header().Set("Access-Control-Allow-Methods", "GET, OPTIONS")
	w.Header().Set("Access-Control-Allow-Headers", "Content-Type")
}

func (b *BridgeServer) handleRoot(w http.ResponseWriter, r *http.Request) {
	setCORS(w)
	if r.URL.Path != "/" {
		http.NotFound(w, r)
		return
	}
	if b.simHTMLPath != "" {
		if _, err := os.Stat(b.simHTMLPath); err == nil {
			http.ServeFile(w, r, b.simHTMLPath)
			return
		}
	}
	w.Header().Set("Content-Type", "text/plain; charset=utf-8")
	_, _ = fmt.Fprintln(w, "follow-preview bridge running. Endpoints: /ws (WebSocket), /events (SSE), /state (JSON)")
}

func (b *BridgeServer) handleState(w http.ResponseWriter, r *http.Request) {
	setCORS(w)
	if r.Method == http.MethodOptions {
		w.WriteHeader(http.StatusNoContent)
		return
	}
	b.mu.Lock()
	latest := b.latest
	b.mu.Unlock()
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	if len(latest) == 0 {
		_, _ = w.Write([]byte("{}"))
		return
	}
	_, _ = w.Write(latest)
}

func (b *BridgeServer) handleSSE(w http.ResponseWriter, r *http.Request) {
	setCORS(w)
	flusher, ok := w.(http.Flusher)
	if !ok {
		http.Error(w, "streaming unsupported", http.StatusInternalServerError)
		return
	}
	w.Header().Set("Content-Type", "text/event-stream")
	w.Header().Set("Cache-Control", "no-cache")
	w.Header().Set("Connection", "keep-alive")

	ch, latest := b.subscribe()
	defer b.unsubscribe(ch)

	if len(latest) > 0 {
		_, _ = fmt.Fprintf(w, "data: %s\n\n", latest)
		flusher.Flush()
	}

	ctx := r.Context()
	keepalive := time.NewTicker(15 * time.Second)
	defer keepalive.Stop()

	for {
		select {
		case <-ctx.Done():
			return
		case <-keepalive.C:
			_, _ = fmt.Fprint(w, ": ping\n\n")
			flusher.Flush()
		case payload, ok := <-ch:
			if !ok {
				return
			}
			_, _ = fmt.Fprintf(w, "data: %s\n\n", payload)
			flusher.Flush()
		}
	}
}

const wsGUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

// handleWS 实现最小化 RFC 6455 服务端 WebSocket 升级与文本帧广播（零外部依赖）。
func (b *BridgeServer) handleWS(w http.ResponseWriter, r *http.Request) {
	key := strings.TrimSpace(r.Header.Get("Sec-WebSocket-Key"))
	if key == "" || !strings.Contains(strings.ToLower(r.Header.Get("Upgrade")), "websocket") {
		http.Error(w, "websocket upgrade required", http.StatusBadRequest)
		return
	}
	hj, ok := w.(http.Hijacker)
	if !ok {
		http.Error(w, "hijack unsupported", http.StatusInternalServerError)
		return
	}
	conn, rw, err := hj.Hijack()
	if err != nil {
		return
	}
	defer conn.Close()

	sum := sha1.Sum([]byte(key + wsGUID))
	accept := base64.StdEncoding.EncodeToString(sum[:])

	_, _ = rw.WriteString(
		"HTTP/1.1 101 Switching Protocols\r\n" +
			"Upgrade: websocket\r\n" +
			"Connection: Upgrade\r\n" +
			"Sec-WebSocket-Accept: " + accept + "\r\n\r\n",
	)
	if err := rw.Flush(); err != nil {
		return
	}

	// 监控客户端关闭或 ping 帧，避免僵死连接
	done := make(chan struct{})
	go func() {
		defer close(done)
		buf := make([]byte, 256)
		for {
			if _, err := conn.Read(buf); err != nil {
				return
			}
		}
	}()

	ch, latest := b.subscribe()
	defer b.unsubscribe(ch)

	if len(latest) > 0 {
		if err := writeWSTextFrame(rw, latest); err != nil {
			return
		}
	}

	for {
		select {
		case <-done:
			return
		case payload, ok := <-ch:
			if !ok {
				return
			}
			_ = conn.SetWriteDeadline(time.Now().Add(2 * time.Second))
			if err := writeWSTextFrame(rw, payload); err != nil {
				return
			}
		}
	}
}

func writeWSTextFrame(rw *bufio.ReadWriter, payload []byte) error {
	if rw == nil {
		return errors.New("nil writer")
	}
	n := len(payload)
	var hdr [10]byte
	hdr[0] = 0x81 // FIN=1, opcode=0x1 (text)
	hLen := 2
	switch {
	case n < 126:
		hdr[1] = byte(n)
	case n <= 65535:
		hdr[1] = 126
		binary.BigEndian.PutUint16(hdr[2:4], uint16(n))
		hLen = 4
	default:
		hdr[1] = 127
		binary.BigEndian.PutUint64(hdr[2:10], uint64(n))
		hLen = 10
	}
	if _, err := rw.Write(hdr[:hLen]); err != nil {
		return err
	}
	if _, err := rw.Write(payload); err != nil {
		return err
	}
	return rw.Flush()
}
