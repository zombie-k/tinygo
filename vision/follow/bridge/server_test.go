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

func TestServerStateAndSSE(t *testing.T) {
	srv := NewServer("")
	addr, err := srv.Start("127.0.0.1:0")
	if err != nil {
		t.Fatalf("start bridge: %v", err)
	}
	defer srv.Close()

	p := follow.DefaultParams(640, 480)
	p.ApplyTrackMode(follow.TrackCascade)
	tr := follow.NewTracker(p)
	boxes := []follow.Box{{X: 400, Y: 140, W: 80, H: 180, Score: 0.9}}
	now := time.Unix(1700000000, 0)
	cmd, dec := tr.UpdateDebug(now, boxes)
	srv.Publish(MakeFrame(now, p, boxes, cmd, dec, 15.0, 22.5))

	resp, err := http.Get("http://" + addr + "/state")
	if err != nil {
		t.Fatalf("get /state: %v", err)
	}
	defer resp.Body.Close()

	var got Frame
	if err := json.NewDecoder(resp.Body).Decode(&got); err != nil {
		t.Fatalf("decode /state: %v", err)
	}
	if got.Decision.State != "TRACK" || got.Decision.Mode != "cascade" || !got.Cmd.YawSet || got.FrameW != 640 {
		t.Fatalf("unexpected bridge frame: %+v", got)
	}

	sseResp, err := http.Get("http://" + addr + "/events")
	if err != nil {
		t.Fatalf("get /events: %v", err)
	}
	defer sseResp.Body.Close()

	sc := bufio.NewScanner(sseResp.Body)
	if !sc.Scan() {
		t.Fatalf("expected SSE line, got EOF")
	}
	if !strings.HasPrefix(sc.Text(), "data: ") {
		t.Fatalf("unexpected SSE line: %q", sc.Text())
	}
}
