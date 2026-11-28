package follow

import (
	"bufio"
	"encoding/json"
	"net/http"
	"strings"
	"testing"
	"time"
)

func TestBridgeServerStateAndSSE(t *testing.T) {
	srv := NewBridgeServer("")
	addr, err := srv.Start("127.0.0.1:0")
	if err != nil {
		t.Fatalf("start bridge: %v", err)
	}
	defer srv.Close()

	p := DefaultParams(640, 480)
	tr := NewTracker(p)
	boxes := []Box{{X: 300, Y: 140, W: 80, H: 180, Score: 0.9}}
	now := time.Unix(1700000000, 0)
	cmd, dec := tr.UpdateDebug(now, boxes)
	srv.Publish(MakeBridgeFrame(now, p, boxes, cmd, dec, 15.0, 22.5))

	// 1. Check /state JSON
	resp, err := http.Get("http://" + addr + "/state")
	if err != nil {
		t.Fatalf("get /state: %v", err)
	}
	defer resp.Body.Close()

	var got BridgeFrame
	if err := json.NewDecoder(resp.Body).Decode(&got); err != nil {
		t.Fatalf("decode /state: %v", err)
	}
	if got.Decision.State != "TRACK" || !got.Decision.HasSelected || got.FrameW != 640 {
		t.Fatalf("unexpected bridge frame: %+v", got)
	}

	// 2. Check /events SSE initial push
	sseResp, err := http.Get("http://" + addr + "/events")
	if err != nil {
		t.Fatalf("get /events: %v", err)
	}
	defer sseResp.Body.Close()

	sc := bufio.NewScanner(sseResp.Body)
	if !sc.Scan() {
		t.Fatalf("expected SSE line, got EOF")
	}
	line := sc.Text()
	if !strings.HasPrefix(line, "data: ") {
		t.Fatalf("unexpected SSE line: %q", line)
	}
}
