// Command pi4b 是树莓派上的交互式控制台：从标准输入读子命令，经 UART1
// （树莓派默认 /dev/serial0）@115200 发给小车并打印响应。
//
// 帧格式与固件 pkg/protocol 一致，子命令与 ioctl 相同（见 link.USAGE），
// 另有 help 与 q|quit|exit。每条命令后只短轮询 30ms 打印刚到达的遥测，不做
// 常驻后台接收；命令权限由固件裁决。退出码：0 正常，1 标准输入错误，
// 3 串口打开失败。
package main

import (
	"bufio"
	"flag"
	"fmt"
	"os"
	"strings"
	"time"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func main() {
	os.Exit(run())
}

// run 打开串口并进入读-执行循环，返回进程退出码。
func run() int {
	port := flag.String("port", "/dev/serial0", "serial port")
	baud := flag.Int("baud", 115200, "baud rate")
	timeout := flag.Duration("timeout", 1500*time.Millisecond, "response timeout")
	flag.Usage = func() {
		fmt.Fprintln(os.Stderr, "usage: pi4b [-port /dev/serial0] [-baud 115200]")
		fmt.Fprintln(os.Stderr, link.USAGE)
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

	armedOrDrove := false
	defer func() {
		if armedOrDrove {
			_ = conn.Send(link.StopFrame(conn.NextSeq()))
		}
	}()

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
			fmt.Println(link.USAGE)
			fmt.Println("  help, q|quit|exit")
			continue
		}

		// 每条命令分配新序号，Request 只认回显同一 Dev/Cmd/Seq 的响应。
		frame, err := link.ParseCommand(words, conn.NextSeq())
		if err != nil {
			fmt.Println("pi4b:", err)
			continue
		}
		if (frame.Dev == protocol.DEV_SYSTEM && frame.Cmd == protocol.CMD_SYSTEM_SET_READY) ||
			(frame.Dev == protocol.DEV_CHASSIS && (frame.Cmd == protocol.CMD_CHASSIS_DRIVE || frame.Cmd == protocol.CMD_CHASSIS_WHEEL)) {
			armedOrDrove = true
		}
		resp, err := conn.Request(frame)
		if err != nil {
			fmt.Println("pi4b:", err)
			continue
		}
		fmt.Println(link.FormatReply(resp))
		if resp.Dev == protocol.DEV_SYSTEM && resp.Cmd == protocol.CMD_SYSTEM_STATUS {
			if st, ok := link.DecodeStatus(resp); ok {
				// Status bit4 是能力位 HasIMU → imu_cap；遥测 bit4 是
				// IMU 健康 → imu（printEvent 仍用 FlagNames）。
				fmt.Printf("mode=%s armed=%d level=%d flags=%s\n",
					link.ModeName(st.Mode), st.Armed, st.Level, link.StatusFlagNames(st.Flags))
			}
		}

		// 把随响应一起到达的遥测事件打印出来再回到提示符；上限 8 帧防高频事件卡死 REPL。
		for drained := 0; drained < 8; drained++ {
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

// printEvent 把主动上报的遥测事件渲染成一行紧凑文本。
func printEvent(f protocol.Frame) {
	if f.Type != protocol.TYPE_EVT || f.Dev != protocol.DEV_SYSTEM || f.Cmd != protocol.CMD_EVT_TELEMETRY {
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
