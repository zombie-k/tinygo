// host/ioctrl 是面向 STM32 小车的串口命令行工具。
//
// 用法：host/ioctrl [-p PORT] [-b BAUD] <命令> [参数...]。
// 除 monitor 外，每次只发送一条请求，打印 2 秒内 seq 匹配的响应后退出；
// monitor 则持续读取并打印总线上的任意数据包（含 EVT 遥测），
// 单次读超时视为总线空闲并继续等待。
//
// 参数在本地先用 argInt 做范围检查，再按协议编码为对应宽度：
// 1 字节（模式/使能/等级/通道/角度）、int8（-100..100 的油门/转向/轮速）、
// 大端 int16/uint16（PID 原始系数）或大端 uint16（舵机脉宽、最大脉冲数）。
package main

import (
	"encoding/binary"
	"errors"
	"flag"
	"fmt"
	"log"
	"os"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// main 解析全局串口参数（-p 端口、-b 波特率）与子命令。
// monitor 模式下无限循环读取数据包（2 秒无数据仅视为空闲）；
// 其它命令构造请求、发送，并在 2 秒内等待 seq 相同的 RSP。
func main() {
	port := flag.String("p", "/dev/rfcomm0", "serial port")
	baud := flag.Int("b", 115200, "baud rate")
	flag.Parse()

	args := flag.Args()
	if len(args) == 0 {
		usage()
		os.Exit(2)
	}

	c, err := link.Open(*port, *baud)
	if err != nil {
		log.Fatalf("打开串口失败: %v", err)
	}
	defer c.Close()

	if args[0] == "monitor" {
		log.Printf("monitor %s @ %d", *port, *baud)
		for {
			p, err := c.ReadOne(2 * time.Second)
			if err != nil {
				if errors.Is(err, link.ErrTimeout) {
					continue
				}
				log.Fatalf("读取失败: %v", err)
			}
			printPacket(p)
		}
	}

	pkt, err := build(args)
	if err != nil {
		log.Fatalf("参数错误: %v", err)
	}
	if err := c.Send(pkt); err != nil {
		log.Fatalf("发送失败: %v", err)
	}
	resp, err := c.ReadResponse(pkt.Seq, 2*time.Second)
	if err != nil {
		log.Fatalf("等待响应失败: %v", err)
	}
	printPacket(resp)
}

// usage 打印命令行用法及各命令参数范围。
func usage() {
	fmt.Fprintln(os.Stderr, `用法:
  host/ioctrl [-p PORT] [-b BAUD] <命令> [参数...]

命令:
  ping
  status
  stop
  mode <0=manual 1=tracker 2=auto 3=link>
  ready <0|1>
  level <0..100>
  drive <throttle -100..100> <turn -100..100>
  wheel <left -100..100> <right -100..100>
  pid <kp> <ki> <kd>
  servo <channel> <angle 0..180>
  pulse <channel> <pulse_us 500..2500>
  center <channel>
  sonar
  tracker
  yaw
  reset-yaw
  speedpid <kp> <ki> <kd>
  closedloop <0|1>
  maxpulses <left> <right>
  monitor`)
}

// build 根据子命令名和参数构造一条 TypeReq 请求包。
// seq 取当前时间纳秒的低 8 位，仅用于把响应与本次请求配对。
func build(args []string) (protocol.Packet, error) {
	seq := uint8(time.Now().UnixNano())
	cmd := args[0]

	switch cmd {
	case "ping":
		// 心跳：无负载，固件回 OK 即可。
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemPing, seq, nil), nil
	case "status":
		// 状态查询：响应的 result 字节后附带 16 字节遥测载荷。
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStatus, seq, nil), nil
	case "stop":
		// 系统级停车：无负载。
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStop, seq, nil), nil
	case "mode":
		// 运行模式：0=manual 1=tracker 2=auto 3=link，负载 1 字节。
		v, err := argInt(args, 1, 0, 3)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetMode, seq, []byte{byte(v)}), nil
	case "ready":
		// 就绪开关：0=未就绪 1=就绪，负载 1 字节。
		v, err := argInt(args, 1, 0, 1)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, seq, []byte{byte(v)}), nil
	case "level":
		// 底盘速度等级 0..100，负载 1 字节。
		v, err := argInt(args, 1, 0, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetLevel, seq, []byte{byte(v)}), nil
	case "drive":
		// 差速驱动：油门/转向均为 -100..100，分别编码为 int8。
		th, err := argInt(args, 1, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		tu, err := argInt(args, 2, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetDrive, seq,
			[]byte{byte(int8(th)), byte(int8(tu))}), nil
	case "wheel":
		// 左右轮速度 -100..100，分别编码为 int8。
		l, err := argInt(args, 1, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		r, err := argInt(args, 2, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetWheel, seq,
			[]byte{byte(int8(l)), byte(int8(r))}), nil
	case "pid":
		// 底盘位置式 PID：kp/ki/kd 为原始整型系数（不做定点缩放），
		// 各按 int16 大端编码，共 6 字节。
		kp, err := argInt(args, 1, -32768, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		ki, err := argInt(args, 2, -32768, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		kd, err := argInt(args, 3, -32768, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		var pl [6]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(int16(kp)))
		binary.BigEndian.PutUint16(pl[2:4], uint16(int16(ki)))
		binary.BigEndian.PutUint16(pl[4:6], uint16(int16(kd)))
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetPID, seq, pl[:]), nil
	case "speedpid":
		// 编码器闭环速度环 PID：系数为非负原始整型（0..32767），
		// 各按 uint16 大端编码，共 6 字节。
		kp, err := argInt(args, 1, 0, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		ki, err := argInt(args, 2, 0, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		kd, err := argInt(args, 3, 0, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		var pl [6]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(kp))
		binary.BigEndian.PutUint16(pl[2:4], uint16(ki))
		binary.BigEndian.PutUint16(pl[4:6], uint16(kd))
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetSpeedPID, seq, pl[:]), nil
	case "closedloop":
		// 编码器闭环开关：0=开环 1=闭环，负载 1 字节。
		v, err := argInt(args, 1, 0, 1)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetClosedLoop, seq, []byte{byte(v)}), nil
	case "maxpulses":
		// 闭环最大脉冲数：左右各 1..65535，按 uint16 大端编码，共 4 字节。
		left, err := argInt(args, 1, 1, 65535)
		if err != nil {
			return protocol.Packet{}, err
		}
		right, err := argInt(args, 2, 1, 65535)
		if err != nil {
			return protocol.Packet{}, err
		}
		var pl [4]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(left))
		binary.BigEndian.PutUint16(pl[2:4], uint16(right))
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetMaxPulses, seq, pl[:]), nil
	case "servo":
		// 舵机角度：通道 0..15 + 角度 0..180 度，各 1 字节。
		ch, err := argInt(args, 1, 0, 15)
		if err != nil {
			return protocol.Packet{}, err
		}
		angle, err := argInt(args, 2, 0, 180)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringSetAngle, seq,
			[]byte{byte(ch), byte(angle)}), nil
	case "pulse":
		// 舵机脉宽模式：直接给定高电平微秒数（500..2500us），绕过角度换算。
		// 负载为 1 字节通道号 + uint16 大端脉宽。
		ch, err := argInt(args, 1, 0, 15)
		if err != nil {
			return protocol.Packet{}, err
		}
		us, err := argInt(args, 2, 500, 2500)
		if err != nil {
			return protocol.Packet{}, err
		}
		var pl [3]byte
		pl[0] = byte(ch)
		binary.BigEndian.PutUint16(pl[1:3], uint16(us))
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringSetPulse, seq, pl[:]), nil
	case "center":
		// 舵机回中：仅通道号 1 字节。
		ch, err := argInt(args, 1, 0, 15)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringCenter, seq, []byte{byte(ch)}), nil
	case "sonar":
		// 触发一次超声波测距，无负载。
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSonar, protocol.CmdSonarRead, seq, nil), nil
	case "tracker":
		// 读取循迹传感器状态，无负载。
		return protocol.NewPacket(protocol.TypeReq, protocol.DevTracker, protocol.CmdTrackerRead, seq, nil), nil
	case "yaw":
		// 读取 IMU 偏航角，无负载。
		return protocol.NewPacket(protocol.TypeReq, protocol.DevIMU, protocol.CmdIMUReadYaw, seq, nil), nil
	case "reset-yaw":
		// 把当前偏航角清零，无负载。
		return protocol.NewPacket(protocol.TypeReq, protocol.DevIMU, protocol.CmdIMUResetYaw, seq, nil), nil
	default:
		return protocol.Packet{}, fmt.Errorf("未知命令 %q", cmd)
	}
}

// argInt 解析 args[idx] 为整数并做闭区间 [min, max] 检查。
// idx 按包含命令名在内的位置计数；参数缺失、非整数或越界均返回错误。
func argInt(args []string, idx, min, max int) (int, error) {
	if len(args) <= idx {
		return 0, fmt.Errorf("缺少第 %d 个参数", idx)
	}
	v, err := strconv.Atoi(args[idx])
	if err != nil {
		return 0, fmt.Errorf("参数 %q 不是整数", args[idx])
	}
	if v < min || v > max {
		return 0, fmt.Errorf("参数 %d 超出范围 %d..%d", v, min, max)
	}
	return v, nil
}

// printPacket 按帧类型打印数据包。
//
// RSP：首字节为 result，非 OK 时只打印头部；System/Status 响应在 result
// 之后附带 16 字节遥测（Payload[1:17]），交给 printTelemetry 解析；
// 其它带负载的响应以十六进制转储。
// EVT：System/Telemetry 事件按 16 字节遥测解析，其余事件整帧转储。
// 其它类型：打印类型、设备、命令、seq 与负载。
func printPacket(p protocol.Packet) {
	switch p.Type {
	case protocol.TypeRsp:
		if p.Len < 1 {
			fmt.Println("空响应")
			return
		}
		fmt.Printf("RSP dev=0x%02X cmd=0x%02X seq=%d result=%d\n",
			p.Dev, p.Cmd, p.Seq, p.Payload[0])
		if p.Payload[0] != protocol.ResultOK {
			return
		}
		if p.Dev == protocol.DevSystem && p.Cmd == protocol.CmdSystemStatus && p.Len >= 17 {
			printTelemetry(p.Payload[1:17])
			return
		}
		if p.Len > 1 {
			fmt.Printf("payload: % X\n", p.Payload[:p.Len])
		}
	case protocol.TypeEvt:
		if p.Dev == protocol.DevSystem && p.Cmd == protocol.EvtTelemetry && p.Len >= 16 {
			printTelemetry(p.Payload[:16])
			return
		}
		fmt.Printf("EVT dev=0x%02X cmd=0x%02X seq=%d payload=% X\n",
			p.Dev, p.Cmd, p.Seq, p.Payload[:p.Len])
	default:
		fmt.Printf("TYPE=0x%02X dev=0x%02X cmd=0x%02X seq=%d payload=% X\n",
			p.Type, p.Dev, p.Cmd, p.Seq, p.Payload[:p.Len])
	}
}

// printTelemetry 把 16 字节大端遥测载荷填入 Packet 后交给 protocol.ParseTelemetry。
// 解析失败时退回十六进制转储；距离字段 0xFFFF（InvalidDistance）表示无效读数。
func printTelemetry(b []byte) {
	var p protocol.Packet
	p.Len = 16
	copy(p.Payload[:], b)
	t, ok := protocol.ParseTelemetry(p)
	if !ok {
		fmt.Printf("telemetry payload: % X\n", b)
		return
	}
	fmt.Printf("mode=%d flags=0x%02X thr=%d turn=%d dist=%dmm ir=0x%04X track=0x%04X yaw=%d L=%d R=%d\n",
		t.Mode, t.Flags, t.Throttle, t.Turn, t.DistanceMM,
		t.IRMask, t.TrackerMask, t.YawCentiDeg, t.SpeedL, t.SpeedR)
}
