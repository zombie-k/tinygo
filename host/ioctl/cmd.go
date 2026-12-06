// Command ioctl 向小车发送一条请求并打印响应，适合脚本与手动排障。
//
// 串口默认 /dev/rfcomm0 @115200，响应超时 1.5s；帧格式与固件完全一致
// （AA 55 ... CRC-8 0xED，整帧最多 42 字节，响应首字节为结果码）。子命令
// 与参数范围见 link.USAGE；命令权限由固件裁决（非 Link 只读+Stop；调参需
// disarmed 或 Link；驱动需 Link+armed）。
// 退出码：0 结果 OK；1 固件返回非 OK；2 命令行/参数错误；3 串口打开失败或
// 响应超时。
package main

import (
	"errors"
	"flag"
	"fmt"
	"os"
	"time"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// options 是命令行可调参数；初始为空，由 flag 包填入默认值。
type options struct {
	port    string
	baud    int
	timeout time.Duration
}

func main() {
	os.Exit(run(os.Args[1:]))
}

// run 是 main 的可测试入口：解析参数、构造并发送一帧，返回进程退出码。
func run(argv []string) int {
	fs := flag.NewFlagSet("ioctl", flag.ContinueOnError)
	fs.SetOutput(os.Stderr)
	opts := options{}
	fs.StringVar(&opts.port, "port", "/dev/rfcomm0", "serial port")
	fs.IntVar(&opts.baud, "baud", 115200, "baud rate")
	fs.DurationVar(&opts.timeout, "timeout", 1500*time.Millisecond, "response timeout")
	fs.Usage = func() {
		fmt.Fprintln(os.Stderr, "usage: ioctl [-port /dev/rfcomm0] [-baud 115200] <command> [args]")
		fmt.Fprintln(os.Stderr, link.USAGE)
	}
	if err := fs.Parse(argv); err != nil {
		return 2
	}
	if fs.NArg() == 0 {
		fs.Usage()
		return 2
	}

	// 先校验子命令/参数再开串口：错误输入既不会占用端口，也不会惊动小车。
	// ioctl 只发一帧，序号固定为 1 即可。
	frame, err := link.ParseCommand(fs.Args(), 1)
	if err != nil {
		fmt.Fprintln(os.Stderr, "ioctl:", err)
		fmt.Fprintln(os.Stderr, link.USAGE)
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

	// 响应首字节是结果码；Status 额外把 5 字节载荷解码成人可读字段。
	// Status 的 bit4 是能力位 HasIMU，用 StatusFlagNames 渲染成 imu_cap；
	// 遥测同名位是 IMU 健康，仍用 FlagNames 渲染成 imu。
	fmt.Println(link.FormatReply(resp))
	if resp.Dev == protocol.DEV_SYSTEM && resp.Cmd == protocol.CMD_SYSTEM_STATUS {
		if st, ok := link.DecodeStatus(resp); ok {
			fmt.Printf("mode=%s armed=%d level=%d flags=%s\n",
				link.ModeName(st.Mode), st.Armed, st.Level, link.StatusFlagNames(st.Flags))
		}
	}
	// 固件明确拒绝（非 OK）时退出码 1，便于 shell 脚本区分“链路通但命令被拒”。
	if resp.Len == 0 || resp.Payload[0] != protocol.RESULT_OK {
		return 1
	}
	return 0
}
