package bridge

import (
	"bufio"
	"encoding/json"
	"net/http"
	"strings"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/vision/follow"
)

func TestBridgeSSEAndStateReusesFollowTypes(t *testing.T) {
	srv := NewServer("")
	addr, err := srv.Start("127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	defer srv.Close()

	p := follow.DefaultParams(640, 480)
	cmd := follow.Command{Throttle: 22, Turn: -10, PitchSet: true, Pitch: 75, YawSet: true, Yaw: 96}
	dec := follow.Decision{State: "TRACK", Mode: follow.TrackCascade, HasSelected: true, SelectedIndex: 0, BoxDistMM: 1850}
	boxes := []follow.Box{{X: 280, Y: 120, W: 80, H: 180, Score: 0.92}}
	srv.Publish(MakeFrame(time.Now(), p, boxes, cmd, dec, 20.0, 12.5))

	resp, err := http.Get("http://" + addr + "/state")
	if err != nil {
		t.Fatal(err)
	}
	defer resp.Body.Close()
	var got Frame
	if err := json.NewDecoder(resp.Body).Decode(&got); err != nil {
		t.Fatal(err)
	}
	if got.Cmd.Pitch != 75 || got.Cmd.Throttle != 22 || got.Decision.State != "TRACK" || len(got.Boxes) != 1 {
		t.Fatalf("unexpected /state frame: %+v", got)
	}

	// 验证 SSE /events 立即回推最新帧
	sseResp, err := http.Get("http://" + addr + "/events")
	if err != nil {
		t.Fatal(err)
	}
	defer sseResp.Body.Close()
	sc := bufio.NewScanner(sseResp.Body)
	if !sc.Scan() {
		t.Fatal("failed to read SSE line")
	}
	line := sc.Text()
	if !strings.HasPrefix(line, "data: ") {
		t.Fatalf("unexpected SSE line: %q", line)
	}
	var sseFrame Frame
	if err := json.Unmarshal([]byte(strings.TrimPrefix(line, "data: ")), &sseFrame); err != nil {
		t.Fatal(err)
	}
	if sseFrame.Params.ForwardPitch != 75 || sseFrame.Cmd.Yaw != 96 {
		t.Fatalf("unexpected SSE frame: %+v", sseFrame)
	}
}
