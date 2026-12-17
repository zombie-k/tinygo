// Package bridge 提供零外部依赖的 PC 实时可视化/3D 仿真桥接服务：
//   - GET /ws      RFC 6455 WebSocket 推送（供 vision/sim/sim3d.html 使用）
//   - GET /events  Server-Sent Events 推送（供 vision/sim/sim3d.py 使用）
//   - GET /state   最新一帧 JSON 快照
//   - GET /        直接托管 3D 仿真 HTML 页面
//
// 本包仅由 PC 调试入口 cmd/follow-preview 引入；树莓派生产进程 cmd/follow 零依赖本包。
package bridge

import (
	"bufio"
	"crypto/sha1"
	"encoding/base64"
	"encoding/binary"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"net"
	"net/http"
	"os"
	"strings"
	"sync"
	"time"

	"github.com/zombie-k/tinygo/vision/follow"
)

// Frame 是通过实时桥接服务推送给 3D 仿真器（sim3d.html / sim3d.py）的单帧 JSON 载荷。
type Frame struct {
	TimestampMs int64       `json:"ts_ms"`    // 本帧采样的 Unix 毫秒时间戳
	FrameW      int         `json:"frame_w"`  // 原始相机图像宽度（像素）
	FrameH      int         `json:"frame_h"`  // 原始相机图像高度（像素）
	FPS         float64     `json:"fps"`      // 实时视觉处理帧率（帧/秒）
	InferMs     float64     `json:"infer_ms"` // 单帧检测器推理耗时（ms）
	Cmd         Cmd         `json:"cmd"`      // 本帧输出给底盘与二维云台的控制指令
	Decision    Decision    `json:"decision"` // 跟随控制律内部状态与误差/估距诊断快照
	Boxes       []Box       `json:"boxes"`    // 检测器本帧输出的全部候选框
	Params      FrameParams `json:"params"`   // 3D 渲染器重建视角与测距几何所需的关键参数
}

// Cmd 是桥接帧中的底盘与云台控制指令序列化结构。
type Cmd struct {
	Throttle int8 `json:"throttle"`          // 底盘油门 [-100,100]
	Turn     int8 `json:"turn"`              // 底盘转向 [-100,100]（右为正）
	Pitch    int  `json:"pitch"`             // 云台俯仰目标角（0..180°）
	YawSet   bool `json:"yaw_set,omitempty"` // 是否启用水平云台轴
	Yaw      int  `json:"yaw"`               // 云台水平目标角（0..180°，90° 正前）
}

// Box 是桥接帧中的像素检测框序列化结构（原点在画面左上角）。
type Box struct {
	X     float64 `json:"x"`     // 左上角 X 像素坐标
	Y     float64 `json:"y"`     // 左上角 Y 像素坐标
	W     float64 `json:"w"`     // 框宽（像素）
	H     float64 `json:"h"`     // 框高（像素）
	Score float64 `json:"score"` // 置信度 [0,1]
}

// Decision 是桥接帧中的跟踪控制律诊断快照（与 follow.Decision 1:1 映射）。
type Decision struct {
	State            string  `json:"state"`               // 状态机状态：TRACK / PAUSED / VETO / HOLD / RETURN / SCAN / IDLE
	Mode             string  `json:"mode"`                // 当前跟踪协同模式：chassis / gimbal / cascade
	HasSelected      bool    `json:"has_selected"`        // 本帧是否选中了有效目标
	SelectedIndex    int     `json:"selected_index"`      // 选中框在 Boxes 中的下标（-1 表示无）
	Selected         Box     `json:"selected"`            // 经 One-Euro 滤波后的选中目标框
	TrackLocked      bool    `json:"track_locked"`        // 是否命中上一目标框的 IoU 连续性锁存
	HorizErr         float64 `json:"horiz_err"`           // 过死区后的归一化水平误差 [-1,1]（右为正）
	VertErr          float64 `json:"vert_err"`            // 过死区后的归一化垂直误差 [-1,1]（下为正）
	HeightRatio      float64 `json:"height_ratio"`        // 目标框高占画幅高比例 h/FrameH
	BoxDistMM        float64 `json:"box_dist_mm"`         // 针孔模型框高估距（mm，<=0 无效）
	PitchDistMM      float64 `json:"pitch_dist_mm"`       // 云台俯仰角三角估距（mm，<=0 无效）
	DistDisagree     bool    `json:"dist_disagree"`       // 双估距是否不一致（触发防误检 VETO 参考）
	BottomClipped    bool    `json:"bottom_clipped"`      // 框底边是否贴近画幅底（脚部出画）
	TopClipped       bool    `json:"top_clipped"`         // 框顶边是否贴近画幅顶（头部出画）
	PitchMoved       bool    `json:"pitch_moved"`         // 本帧俯仰角是否发生变化
	YawMoved         bool    `json:"yaw_moved"`           // 本帧水平角是否发生变化
	YawOffsetDeg     float64 `json:"yaw_offset_deg"`      // 云台相对车头的有符号水平偏角（度，右为正）
	ChassisYawErrDeg float64 `json:"chassis_yaw_err_deg"` // 串级外环过死区后的底盘追随偏航角误差（度）
}

// FrameParams 是 3D 可视化前端还原相机视锥、地面投影与死区框所需的控制参数子集。
type FrameParams struct {
	CamHeightMM    float64 `json:"cam_height_mm"`    // 摄像头光心离地高度（mm）
	PersonHeightMM float64 `json:"person_height_mm"` // 目标参考身高（mm）
	TorsoCenterMM  float64 `json:"torso_center_mm"`  // 目标框中心参考离地高度（mm）
	VFOVDeg        float64 `json:"vfov_deg"`         // 相机垂直视场角（度）
	LevelPitch     int     `json:"level_pitch"`      // 俯仰舵机水平参考角（度，默认 90）
	PitchSign      float64 `json:"pitch_sign"`       // 俯仰舵机方向符号（+1/-1）
	ForwardYaw     int     `json:"forward_yaw"`      // 水平舵机正前参考角（度，默认 90）
	YawSign        float64 `json:"yaw_sign"`         // 水平舵机方向符号（+1/-1）
	YawEnabled     bool    `json:"yaw_enabled"`      // 当前是否启用水平云台轴
	Deadzone       float64 `json:"deadzone"`         // 水平归一化死区半宽
	DisagreeRatio  float64 `json:"disagree_ratio"`   // 双估距相对误差否决阈值
}

// MakeFrame 将单帧检测框、控制指令和调试决策打包成桥接 JSON 帧。
func MakeFrame(now time.Time, p follow.Params, boxes []follow.Box, cmd follow.Command, dec follow.Decision, fps, inferMs float64) Frame {
	outBoxes := make([]Box, len(boxes))
	for i, b := range boxes {
		outBoxes[i] = Box{X: b.X, Y: b.Y, W: b.W, H: b.H, Score: b.Score}
	}
	yaw := cmd.Yaw
	if !cmd.YawSet {
		yaw = p.ForwardYaw
		if yaw == 0 {
			yaw = 90
		}
	}
	return Frame{
		TimestampMs: now.UnixMilli(),
		FrameW:      int(p.FrameW),
		FrameH:      int(p.FrameH),
		FPS:         fps,
		InferMs:     inferMs,
		Cmd: Cmd{
			Throttle: cmd.Throttle,
			Turn:     cmd.Turn,
			Pitch:    cmd.Pitch,
			YawSet:   cmd.YawSet,
			Yaw:      yaw,
		},
		Decision: Decision{
			State:         dec.State,
			Mode:          string(dec.Mode),
			HasSelected:   dec.HasSelected,
			SelectedIndex: dec.SelectedIndex,
			Selected: Box{
				X: dec.Selected.X, Y: dec.Selected.Y,
				W: dec.Selected.W, H: dec.Selected.H, Score: dec.Selected.Score,
			},
			TrackLocked:      dec.TrackLocked,
			HorizErr:         dec.HorizErr,
			VertErr:          dec.VertErr,
			HeightRatio:      dec.HeightRatio,
			BoxDistMM:        dec.BoxDistMM,
			PitchDistMM:      dec.PitchDistMM,
			DistDisagree:     dec.DistDisagree,
			BottomClipped:    dec.BottomClipped,
			TopClipped:       dec.TopClipped,
			PitchMoved:       dec.PitchMoved,
			YawMoved:         dec.YawMoved,
			YawOffsetDeg:     dec.YawOffsetDeg,
			ChassisYawErrDeg: dec.ChassisYawErrDeg,
		},
		Boxes: outBoxes,
		Params: FrameParams{
			CamHeightMM:    p.CamHeightMM,
			PersonHeightMM: p.PersonHeightMM,
			TorsoCenterMM:  p.TorsoCenterMM,
			VFOVDeg:        p.VFOVDeg,
			LevelPitch:     p.LevelPitch,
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

// Server 提供实时 WebSocket / SSE / JSON 桥接服务。
type Server struct {
	simHTMLPath string

	mu     sync.Mutex
	closed bool
	latest []byte
	subs   map[chan []byte]struct{}
	srv    *http.Server
	ln     net.Listener
}

// NewServer 创建桥接服务器实例（调用 Start 开始监听）。
func NewServer(simHTMLPath string) *Server {
	return &Server{
		simHTMLPath: simHTMLPath,
		subs:        make(map[chan []byte]struct{}),
	}
}

// Start 在 addr（如 ":8765" 或 "127.0.0.1:0"）上异步启动 HTTP/WS/SSE 服务。
func (b *Server) Start(addr string) (string, error) {
	ln, err := net.Listen("tcp", addr)
	if err != nil {
		return "", err
	}
	mux := http.NewServeMux()
	mux.HandleFunc("/ws", b.handleWS)
	mux.HandleFunc("/events", b.handleSSE)
	mux.HandleFunc("/state", b.handleState)
	mux.HandleFunc("/", b.handleRoot)

	b.mu.Lock()
	b.ln = ln
	b.srv = &http.Server{
		Handler:           mux,
		ReadHeaderTimeout: 5 * time.Second,
		IdleTimeout:       60 * time.Second,
	}
	srv := b.srv
	b.mu.Unlock()
	go func() {
		_ = srv.Serve(ln)
	}()
	return ln.Addr().String(), nil
}

// Close 关闭监听端口与所有订阅通道。
func (b *Server) Close() error {
	b.mu.Lock()
	b.closed = true
	srv := b.srv
	for ch := range b.subs {
		delete(b.subs, ch)
		close(ch)
	}
	b.mu.Unlock()
	if srv != nil {
		return srv.Close()
	}
	return nil
}

// Publish 广播最新一帧数据。慢消费者自动丢弃旧帧，永不阻塞检测主循环。
func (b *Server) Publish(frame Frame) {
	payload, err := json.Marshal(frame)
	if err != nil {
		return
	}
	b.mu.Lock()
	if b.closed {
		b.mu.Unlock()
		return
	}
	b.latest = payload
	for ch := range b.subs {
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
	b.mu.Unlock()
}

func (b *Server) subscribe() (chan []byte, []byte, bool) {
	ch := make(chan []byte, 2)
	b.mu.Lock()
	if b.closed || len(b.subs) >= maxBridgeSubs {
		close(ch)
		b.mu.Unlock()
		return ch, nil, false
	}
	b.subs[ch] = struct{}{}
	latest := b.latest
	b.mu.Unlock()
	return ch, latest, true
}

func (b *Server) unsubscribe(ch chan []byte) {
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

func (b *Server) handleRoot(w http.ResponseWriter, r *http.Request) {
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

func (b *Server) handleState(w http.ResponseWriter, r *http.Request) {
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

func (b *Server) handleSSE(w http.ResponseWriter, r *http.Request) {
	setCORS(w)
	flusher, ok := w.(http.Flusher)
	if !ok {
		http.Error(w, "streaming unsupported", http.StatusInternalServerError)
		return
	}
	w.Header().Set("Content-Type", "text/event-stream")
	w.Header().Set("Cache-Control", "no-cache")
	w.Header().Set("Connection", "keep-alive")

	ch, latest, okSub := b.subscribe()
	if !okSub {
		http.Error(w, "too many subscribers", http.StatusServiceUnavailable)
		return
	}
	defer b.unsubscribe(ch)

	if len(latest) > 0 {
		if _, err := fmt.Fprintf(w, "data: %s\n\n", latest); err != nil {
			return
		}
		flusher.Flush()
	}

	ctx := r.Context()
	// 2s 保活（短于 sim_core.py 5s 读超时，杜绝空闲 SSE 每 5s 假超时断连重连）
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

const wsGUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

func (b *Server) handleWS(w http.ResponseWriter, r *http.Request) {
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

	var writeMu sync.Mutex
	done := make(chan struct{})
	go func() {
		defer close(done)
		for {
			op, pl, err := readWSClientFrame(rw.Reader)
			if err != nil {
				return
			}
			switch op {
			case 0x8: // Close
				writeMu.Lock()
				_ = conn.SetWriteDeadline(time.Now().Add(time.Second))
				_ = writeWSControlFrame(rw, 0x8, nil)
				writeMu.Unlock()
				return
			case 0x9: // Ping -> Pong
				writeMu.Lock()
				_ = conn.SetWriteDeadline(time.Now().Add(time.Second))
				_ = writeWSControlFrame(rw, 0xA, pl)
				writeMu.Unlock()
			}
		}
	}()

	ch, latest, okSub := b.subscribe()
	if !okSub {
		return
	}
	defer b.unsubscribe(ch)

	if len(latest) > 0 {
		writeMu.Lock()
		_ = conn.SetWriteDeadline(time.Now().Add(2 * time.Second))
		err := writeWSTextFrame(rw, latest)
		writeMu.Unlock()
		if err != nil {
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
			writeMu.Lock()
			_ = conn.SetWriteDeadline(time.Now().Add(2 * time.Second))
			err := writeWSTextFrame(rw, payload)
			writeMu.Unlock()
			if err != nil {
				return
			}
		}
	}
}

func readWSClientFrame(r *bufio.Reader) (byte, []byte, error) {
	var hdr [2]byte
	if _, err := io.ReadFull(r, hdr[:]); err != nil {
		return 0, nil, err
	}
	opcode := hdr[0] & 0x0F
	masked := (hdr[1] & 0x80) != 0
	length := uint64(hdr[1] & 0x7F)
	switch length {
	case 126:
		var ext [2]byte
		if _, err := io.ReadFull(r, ext[:]); err != nil {
			return 0, nil, err
		}
		length = uint64(ext[0])<<8 | uint64(ext[1])
	case 127:
		var ext [8]byte
		if _, err := io.ReadFull(r, ext[:]); err != nil {
			return 0, nil, err
		}
		length = 0
		for _, b := range ext {
			length = (length << 8) | uint64(b)
		}
	}
	if length > 64*1024 {
		return 0, nil, io.ErrShortBuffer
	}
	var maskKey [4]byte
	if masked {
		if _, err := io.ReadFull(r, maskKey[:]); err != nil {
			return 0, nil, err
		}
	}
	var payload []byte
	if length > 0 {
		payload = make([]byte, length)
		if _, err := io.ReadFull(r, payload); err != nil {
			return 0, nil, err
		}
		if masked {
			for i := range payload {
				payload[i] ^= maskKey[i%4]
			}
		}
	}
	return opcode, payload, nil
}

func writeWSControlFrame(rw *bufio.ReadWriter, opcode byte, payload []byte) error {
	if len(payload) > 125 {
		payload = payload[:125]
	}
	hdr := [2]byte{0x80 | (opcode & 0x0F), byte(len(payload))}
	if _, err := rw.Write(hdr[:]); err != nil {
		return err
	}
	if len(payload) > 0 {
		if _, err := rw.Write(payload); err != nil {
			return err
		}
	}
	return rw.Flush()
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
