// 简易上位机：发 Ping / Drive / 读遥测事件。
//
//	go run ./host/ioctl -port /dev/ttyUSB0 -ping
//	go run ./host/ioctl -port /dev/ttyUSB0 -drive 40,0
package main

import (
	"flag"
	"fmt"
	"log"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"go.bug.st/serial"
)

func main() {
	portName := flag.String("port", "/dev/ttyUSB0", "serial port")
	ping := flag.Bool("ping", false, "send system ping")
	drive := flag.String("drive", "", "throttle,turn int8 e.g. 40,0")
	ready := flag.Int("ready", -1, "1=arm 0=disarm -1=skip")
	tele := flag.Int("tele", -1, "1=on 0=off -1=skip")
	listen := flag.Duration("listen", 2*time.Second, "listen for events after send")
	flag.Parse()

	port, err := serial.Open(*portName, &serial.Mode{BaudRate: 115200})
	if err != nil {
		log.Fatal(err)
	}
	defer port.Close()

	seq := uint8(1)
	send := func(f protocol.Frame) {
		var buf [protocol.MaxFrame]byte
		n := protocol.Encode(f, buf[:])
		if _, err := port.Write(buf[:n]); err != nil {
			log.Fatal(err)
		}
		fmt.Printf("TX %d bytes dev=%d cmd=%d\n", n, f.Dev, f.Cmd)
	}

	if *ping {
		send(protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemPing, seq, nil))
		seq++
	}
	if *ready >= 0 {
		send(protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, seq, []byte{byte(*ready)}))
		seq++
	}
	if *tele >= 0 {
		send(protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetTelemetry, seq, []byte{byte(*tele)}))
		seq++
	}
	if *drive != "" {
		var th, tu int
		if _, err := fmt.Sscanf(*drive, "%d,%d", &th, &tu); err != nil {
			log.Fatal(err)
		}
		send(protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, seq, []byte{byte(int8(th)), byte(int8(tu))}))
		seq++
	}

	dec := protocol.NewDecoder()
	deadline := time.Now().Add(*listen)
	tmp := make([]byte, 64)
	for time.Now().Before(deadline) {
		_ = port.SetReadTimeout(50 * time.Millisecond)
		n, err := port.Read(tmp)
		if err != nil || n == 0 {
			continue
		}
		for i := 0; i < n; i++ {
			f, ok := dec.Feed(tmp[i])
			if !ok {
				continue
			}
			if f.Type == protocol.TypeEvt && f.Cmd == protocol.CmdEvtTelemetry {
				if t, ok := protocol.DecodeTelemetry(f); ok {
					fmt.Printf("TELE mode=%d flags=%02x thr=%d turn=%d dist=%d yaw=%d enc=%d/%d\n",
						t.Mode, t.Flags, t.Throttle, t.Turn, t.DistanceMM, t.YawCenti, t.EncL, t.EncR)
				}
				continue
			}
			fmt.Printf("RX type=%d dev=%d cmd=%d len=%d raw=%x\n", f.Type, f.Dev, f.Cmd, f.Len, f.Payload[:f.Len])
		}
	}
}
