package link

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

// TestFeedKeepsAllFrames 验证一次 feed 收到两个连续帧时全部保留在待取队列，
// 而不是只留下最后一帧（对应“一次串口读取可能包含多帧”的场景）。
func TestFeedKeepsAllFrames(t *testing.T) {
	var stream []byte
	for _, seq := range []uint8{1, 2} {
		p := protocol.NewPacket(protocol.TypeRsp, protocol.DevSystem, protocol.CmdSystemPing, seq, nil)
		var buf [protocol.MaxFrameLen]byte
		n := p.Encode(buf[:])
		stream = append(stream, buf[:n]...)
	}
	c := &Client{parser: protocol.NewParser()}
	c.feed(stream)
	if len(c.pending) != 2 {
		t.Fatalf("pending=%d, want 2", len(c.pending))
	}
	if c.pending[0].Seq != 1 || c.pending[1].Seq != 2 {
		t.Fatalf("seqs = %d,%d, want 1,2", c.pending[0].Seq, c.pending[1].Seq)
	}
}

// TestFeedHandlesSplitFrame 验证帧被拆成两段到达时，解析器跨 feed 调用保持状态：
// 前半段不产生数据包，后半段补齐后恰好产生一个完整包。
func TestFeedHandlesSplitFrame(t *testing.T) {
	p := protocol.NewPacket(protocol.TypeRsp, protocol.DevSystem, protocol.CmdSystemPing, 7, []byte{1, 2})
	var buf [protocol.MaxFrameLen]byte
	n := p.Encode(buf[:])
	c := &Client{parser: protocol.NewParser()}

	c.feed(buf[:n/2])
	if len(c.pending) != 0 {
		t.Fatalf("pending=%d after first chunk, want 0", len(c.pending))
	}

	c.feed(buf[n/2 : n])
	if len(c.pending) != 1 {
		t.Fatalf("pending=%d, want 1", len(c.pending))
	}
	if c.pending[0].Seq != 7 || c.pending[0].Len != 2 {
		t.Fatalf("packet seq=%d len=%d, want seq=7 len=2", c.pending[0].Seq, c.pending[0].Len)
	}
}

// ReadOne 必须先返回队列中的包，且不读取串口（此处 port 为 nil）。
// 按 FIFO 顺序连续取走两个包后，队列应被清空。
func TestReadOneDrainsPending(t *testing.T) {
	first := protocol.NewPacket(protocol.TypeRsp, protocol.DevSystem, protocol.CmdSystemPing, 1, nil)
	second := protocol.NewPacket(protocol.TypeRsp, protocol.DevSystem, protocol.CmdSystemPing, 2, nil)
	c := &Client{parser: protocol.NewParser(), pending: []protocol.Packet{first, second}}

	for i, want := range []uint8{1, 2} {
		got, err := c.ReadOne(0)
		if err != nil {
			t.Fatalf("ReadOne #%d: %v", i, err)
		}
		if got.Seq != want {
			t.Fatalf("ReadOne #%d seq=%d, want %d", i, got.Seq, want)
		}
	}
	if len(c.pending) != 0 {
		t.Fatalf("pending=%d after drain, want 0", len(c.pending))
	}
}
