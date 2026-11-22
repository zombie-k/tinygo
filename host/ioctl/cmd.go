// Command ioctl sends one request to a car and prints the reply.
//
// The wire format is pkg/protocol (0xAA 0x55 ... CRC8 0xED, at most 42
// bytes). Both production cars answer every request with a response frame
// whose first payload byte is the result code.
package main

import (
	"errors"
	"flag"
	"fmt"
	"os"
	"time"

	"github.com/zombie-k/tinygo/host/internal/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

type options struct {
	port    string
	baud    int
	timeout time.Duration
}

func main() {
	os.Exit(run(os.Args[1:]))
}

func run(argv []string) int {
	fs := flag.NewFlagSet("ioctl", flag.ContinueOnError)
	fs.SetOutput(os.Stderr)
	opts := options{}
	fs.StringVar(&opts.port, "port", "/dev/rfcomm0", "serial port")
	fs.IntVar(&opts.baud, "baud", 115200, "baud rate")
	fs.DurationVar(&opts.timeout, "timeout", 1500*time.Millisecond, "response timeout")
	fs.Usage = func() {
		fmt.Fprintln(os.Stderr, "usage: ioctl [-port /dev/rfcomm0] [-baud 115200] <command> [args]")
		fmt.Fprintln(os.Stderr, link.Usage)
	}
	if err := fs.Parse(argv); err != nil {
		return 2
	}
	if fs.NArg() == 0 {
		fs.Usage()
		return 2
	}

	// Parse before opening the port so bad CLI input never touches the car.
	frame, err := link.ParseCommand(fs.Args(), 1)
	if err != nil {
		fmt.Fprintln(os.Stderr, "ioctl:", err)
		fmt.Fprintln(os.Stderr, link.Usage)
		return 2
	}

	conn, err := link.Open(opts.port, opts.baud, opts.timeout)
	if err != nil {
		fmt.Fprintf(os.Stderr, "ioctl: open %s: %v\n", opts.port, err)
		return 3
	}
	defer conn.Close()

	resp, err := conn.Request(frame)
	if err != nil {
		if errors.Is(err, link.ErrTimeout) {
			fmt.Fprintf(os.Stderr, "ioctl: %v after %s\n", err, opts.timeout)
		} else {
			fmt.Fprintf(os.Stderr, "ioctl: %v\n", err)
		}
		return 3
	}

	fmt.Println(link.FormatReply(resp))
	if resp.Cmd == protocol.CmdSystemStatus {
		if st, ok := link.DecodeStatus(resp); ok {
			fmt.Printf("mode=%s armed=%d level=%d flags=%s\n",
				link.ModeName(st.Mode), st.Armed, st.Level, link.FlagNames(st.Flags))
		}
	}
	if resp.Len == 0 || resp.Payload[0] != protocol.ResultOK {
		return 1
	}
	return 0
}
