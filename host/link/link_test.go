package link

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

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
