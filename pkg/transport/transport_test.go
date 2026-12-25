package transport

import (
	"bytes"
	"encoding/json"
	"net"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
)

func TestParseEndpoint(t *testing.T) {
	ep, err := ParseEndpoint("udp://192.168.1.50:9000/")
	if err != nil || ep.Kind != EndpointUDP || ep.Address != "192.168.1.50:9000" {
		t.Fatalf("ParseEndpoint udp = (%+v, %v)", ep, err)
	}
	ep, err = ParseEndpoint("serial:///dev/ttyUSB0")
	if err != nil || ep.Kind != EndpointSerial || ep.Address != "/dev/ttyUSB0" {
		t.Fatalf("ParseEndpoint serial = (%+v, %v)", ep, err)
	}
	if _, err := ParseEndpoint("udp://192.168.1.50:99999"); err == nil {
		t.Fatal("expected error for invalid udp port")
	}
}

func TestUDPIndependentRXDispatchAndAgentRPC(t *testing.T) {
	srv, err := net.ListenUDP("udp", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1), Port: 0})
	if err != nil {
		t.Fatal(err)
	}
	defer srv.Close()

	// 模拟服务端：收到 AgentCmd 回传匹配的 req_id；收到 ProtoTx 回传 Ping RSP + 同时推送大媒体帧。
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
			switch pkt.Channel {
			case relay.ChanAgentCmd:
				var cmd relay.AgentCmd
				if json.Unmarshal(pkt.Payload, &cmd) == nil && cmd.Op != relay.OpUnsubscribe {
					rspRaw, _ := json.Marshal(relay.AgentRsp{ReqID: cmd.ReqID, OK: true, Owner: relay.OwnerPC, VisionMode: relay.VisionStream})
					fid++
					chunks, _ := relay.Split(relay.ChanAgentRsp, fid, rspRaw, relay.DefaultMTU)
					for _, c := range chunks {
						_, _ = srv.WriteToUDP(c, raddr)
					}
				}
			case relay.ChanProtoTx:
				// 先推一帧多分片媒体帧，再推 ProtoRx 应答，验证独立 rxLoop 同时分发且不阻塞 RPC。
				tel := protocol.Telemetry{Mode: protocol.MODE_OFFBOARD, GimbalPitchDeg: 75}
				mfRaw, _ := relay.EncodeMediaFrame(relay.MediaFrame{
					Meta: relay.FrameMeta{TimestampMs: 1234, Owner: relay.OwnerPC, Telemetry: &tel},
					JPEG: bytes.Repeat([]byte{0xAB}, 3000),
				})
				fid++
				for _, c := range mustSplit(t, relay.ChanMediaFrame, fid, mfRaw) {
					_, _ = srv.WriteToUDP(c, raddr)
				}
				var dec protocol.Decoder
				for _, b := range pkt.Payload {
					if fr, ok := dec.Feed(b); ok {
						rsp := protocol.NewFrame(protocol.TYPE_RSP, fr.Dev, fr.Cmd, fr.Seq, []byte{byte(protocol.RESULT_OK)})
						var enc [protocol.MAX_FRAME]byte
						m := protocol.Encode(rsp, enc[:])
						fid++
						for _, c := range mustSplit(t, relay.ChanProtoRx, fid, enc[:m]) {
							_, _ = srv.WriteToUDP(c, raddr)
						}
					}
				}
			}
		}
	}()

	conn, err := Open("udp://"+srv.LocalAddr().String(), 115200, 1*time.Second)
	if err != nil {
		t.Fatal(err)
	}
	defer conn.Close()

	mediaCh := make(chan relay.MediaFrame, 1)
	conn.SetMediaHandler(func(mf relay.MediaFrame) {
		select {
		case mediaCh <- mf:
		default:
		}
	})

	// 1. 验证控制面 AgentCmd req_id 匹配 RPC
	rsp, err := conn.RequestAgentCmd(relay.AgentCmd{Op: relay.OpGetState}, 1*time.Second)
	if err != nil || !rsp.OK || rsp.ReqID == 0 || rsp.Owner != relay.OwnerPC {
		t.Fatalf("RequestAgentCmd = (%+v, %v)", rsp, err)
	}

	// 2. 验证串口协议 Request 与大媒体帧回调并行无阻塞
	pingRsp, err := conn.Request(protocol.PingFrame(conn.NextSeq()))
	if err != nil || pingRsp.Type != protocol.TYPE_RSP || protocol.Result(pingRsp.Payload[0]) != protocol.RESULT_OK {
		t.Fatalf("Ping Request = (%+v, %v)", pingRsp, err)
	}
	select {
	case mf := <-mediaCh:
		if mf.Meta.Telemetry == nil || mf.Meta.Telemetry.GimbalPitchDeg != 75 || len(mf.JPEG) != 3000 {
			t.Fatalf("unexpected MediaFrame: %+v jpeg=%d", mf.Meta, len(mf.JPEG))
		}
	case <-time.After(1 * time.Second):
		t.Fatal("timed out waiting for async MediaFrame callback")
	}
}

func mustSplit(t *testing.T, ch relay.Channel, fid uint32, raw []byte) [][]byte {
	t.Helper()
	chunks, err := relay.Split(ch, fid, raw, relay.DefaultMTU)
	if err != nil {
		t.Fatal(err)
	}
	return chunks
}
