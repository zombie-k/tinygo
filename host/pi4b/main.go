// Command pi4b is an interactive console for a car over UART1 (/dev/serial0
// on a Raspberry Pi). It uses the shared pkg/protocol frame format.
package main

import (
	"bufio"
	"flag"
	"fmt"
	"os"
	"strings"
	"time"

	"github.com/zombie-k/tinygo/host/internal/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func main() {
	os.Exit(run())
}

func run() int {
	port := flag.String("port", "/dev/serial0", "serial port")
	baud := flag.Int("baud", 115200, "baud rate")
	timeout := flag.Duration("timeout", 1500*time.Millisecond, "response timeout")
	flag.Usage = func() {
		fmt.Fprintln(os.Stderr, "usage: pi4b [-port /dev/serial0] [-baud 115200]")
		fmt.Fprintln(os.Stderr, link.Usage)
		fmt.Fprintln(os.Stderr, "  help, q|quit|exit")
	}
	flag.Parse()

	conn, err := link.Open(*port, *baud, *timeout)
	if err != nil {
		fmt.Fprintf(os.Stderr, "pi4b: open %s: %v\n", *port, err)
		return 3
	}
	defer conn.Close()

	fmt.Printf("connected to %s @ %d\n", *port, *baud)
	fmt.Println("type 'help' for commands, 'q' to quit")

	scanner := bufio.NewScanner(os.Stdin)
	for {
		fmt.Print("> ")
		if !scanner.Scan() {
			break
		}
		words := strings.Fields(scanner.Text())
		if len(words) == 0 {
			continue
		}
		switch words[0] {
		case "q", "quit", "exit":
			return 0
		case "help", "?":
			fmt.Println(link.Usage)
			fmt.Println("  help, q|quit|exit")
			continue
		}

		frame, err := link.ParseCommand(words, conn.NextSeq())
		if err != nil {
			fmt.Println("pi4b:", err)
			continue
		}
		resp, err := conn.Request(frame)
		if err != nil {
			fmt.Println("pi4b:", err)
			continue
		}
		fmt.Println(link.FormatReply(resp))
		if resp.Cmd == protocol.CmdSystemStatus {
			if st, ok := link.DecodeStatus(resp); ok {
				fmt.Printf("mode=%s armed=%d level=%d flags=%s\n",
					link.ModeName(st.Mode), st.Armed, st.Level, link.FlagNames(st.Flags))
			}
		}

		// Print any telemetry that arrived with the reply, then return to the
		// prompt. A short window keeps the console responsive.
		for {
			ev, ok, err := conn.Poll(30 * time.Millisecond)
			if err != nil || !ok {
				break
			}
			printEvent(ev)
		}
	}
	if err := scanner.Err(); err != nil {
		fmt.Fprintln(os.Stderr, "pi4b: stdin:", err)
		return 1
	}
	return 0
}

// printEvent renders unsolicited telemetry events as one compact line.
func printEvent(f protocol.Frame) {
	if f.Type != protocol.TypeEvt || f.Cmd != protocol.CmdEvtTelemetry {
		return
	}
	t, ok := protocol.DecodeTelemetry(f)
	if !ok {
		return
	}
	dist := "invalid"
	if t.DistanceMM != 0xFFFF {
		dist = fmt.Sprintf("%dmm", t.DistanceMM)
	}
	yaw := int(t.YawCenti)
	sign := ""
	if yaw < 0 {
		sign = "-"
		yaw = -yaw
	}
	fmt.Printf("[telemetry] mode=%s dist=%s ir=0x%04X line=0x%04X yaw=%s%d.%02d enc=%d/%d flags=%s\n",
		link.ModeName(t.Mode), dist, t.IRMask, t.LineMask,
		sign, yaw/100, yaw%100, t.EncL, t.EncR,
		link.FlagNames(t.Flags))
}
