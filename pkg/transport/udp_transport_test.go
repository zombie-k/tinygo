package transport

import (
	"bytes"
	"net"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
)

func TestOpenUDPRequestAndMediaCallback(t *testing.T) {
	srvAddr, err := net.ResolveUDPAddr("udp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	srv, err := net.ListenUDP("udp", srvAddr)
	if err != nil {
		t.Fatal(err)
	}
	defer srv.Close()

	wantJPEG := []byte{0xFF, 0xD8, 0x11, 0x22, 0x33, 0xFF, 0xD9}
	mediaGot := make(chan relay.MediaFrame, 1)

	go func() {
		buf := make([]byte, relay.MaxPacketBytes)
		var fid uint32
		for {
			n, raddr, err := srv.ReadFromUDP(buf)
			if err != nil {
				return
			}
			pkt, err := relay.DecodeChunk(buf[:n])
			if err != nil {
				continue
			}
			if pkt.Channel == relay.ChanProtoTx {
				var dec protocol.Decoder
				for _, b := range pkt.Payload {
					if fr, ok := dec.Feed(b); ok {
						// 先推一帧多片 MEDIA_FRAME，再回标准 Ping RSP，验证双通道复用互不干扰
						mfRaw, _ := relay.EncodeMediaFrame(relay.MediaFrame{
							Meta: relay.FrameMeta{Owner: relay.OwnerPC},
							JPEG: wantJPEG,
						})
						fid++
						chunks, _ := relay.Split(relay.ChanMediaFrame, fid, mfRaw, 16)
						for _, c := range chunks {
							_, _ = srv.WriteToUDP(c, raddr)
						}

						var rspBuf [protocol.MAX_FRAME]byte
						rsp := protocol.Frame{
							Type:    protocol.TYPE_RSP,
							Dev:     fr.Dev,
							Cmd:     fr.Cmd,
							Seq:     fr.Seq,
							Len:     1,
							Payload: [protocol.MAX_PAYLOAD]byte{protocol.RESULT_OK},
						}
						rn := protocol.Encode(rsp, rspBuf[:])
						fid++
						_, _ = srv.WriteToUDP(relay.EncodeChunk(relay.ChanProtoRx, fid, 0, 1, rspBuf[:rn]), raddr)
					}
				}
			}
		}
	}()

	conn, err := Open("udp://"+srv.LocalAddr().String(), 115200, time.Second)
	if err != nil {
		t.Fatalf("Open udp: %v", err)
	}
	defer conn.Close()
	if !conn.IsUDP() {
		t.Fatal("expected IsUDP=true")
	}
	conn.SetMediaHandler(func(mf relay.MediaFrame) {
		select {
		case mediaGot <- mf:
		default:
		}
	})

	rsp, err := conn.Request(protocol.PingFrame(conn.NextSeq()))
	if err != nil {
		t.Fatalf("UDP Request Ping: %v", err)
	}
	if rsp.Len < 1 || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("unexpected ping rsp: %+v", rsp)
	}
	select {
	case mf := <-mediaGot:
		if !bytes.Equal(mf.JPEG, wantJPEG) || mf.Meta.Owner != relay.OwnerPC {
			t.Fatalf("unexpected media frame: %+v", mf)
		}
	case <-time.After(time.Second):
		t.Fatal("timed out waiting for media frame over UDP")
	}
}

func TestParseEndpoint(t *testing.T) {
	cases := []struct {
		raw      string
		wantKind EndpointKind
		wantAddr string
		wantErr  bool
	}{
		{"/dev/ttyUSB0", EndpointSerial, "/dev/ttyUSB0", false},
		{"serial:///dev/rfcomm0", EndpointSerial, "/dev/rfcomm0", false},
		{"udp://192.168.1.50:9000", EndpointUDP, "192.168.1.50:9000", false},
		{"udp://raspberrypi.local:9000/", EndpointUDP, "raspberrypi.local:9000", false},
		{"", "", "", true},
		{"udp://no-port", "", "", true},
	}
	for _, tc := range cases {
		ep, err := ParseEndpoint(tc.raw)
		if (err != nil) != tc.wantErr {
			t.Fatalf("ParseEndpoint(%q) err=%v wantErr=%v", tc.raw, err, tc.wantErr)
		}
		if !tc.wantErr && (ep.Kind != tc.wantKind || ep.Address != tc.wantAddr) {
			t.Fatalf("ParseEndpoint(%q) = %+v, want (%s, %s)", tc.raw, ep, tc.wantKind, tc.wantAddr)
		}
	}
}
