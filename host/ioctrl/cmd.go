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

func build(args []string) (protocol.Packet, error) {
	seq := uint8(time.Now().UnixNano())
	cmd := args[0]

	switch cmd {
	case "ping":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemPing, seq, nil), nil
	case "status":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStatus, seq, nil), nil
	case "stop":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStop, seq, nil), nil
	case "mode":
		v, err := argInt(args, 1, 0, 3)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetMode, seq, []byte{byte(v)}), nil
	case "ready":
		v, err := argInt(args, 1, 0, 1)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, seq, []byte{byte(v)}), nil
	case "level":
		v, err := argInt(args, 1, 0, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetLevel, seq, []byte{byte(v)}), nil
	case "drive":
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
		v, err := argInt(args, 1, 0, 1)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetClosedLoop, seq, []byte{byte(v)}), nil
	case "maxpulses":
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
		ch, err := argInt(args, 1, 0, 15)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringCenter, seq, []byte{byte(ch)}), nil
	case "sonar":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSonar, protocol.CmdSonarRead, seq, nil), nil
	case "tracker":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevTracker, protocol.CmdTrackerRead, seq, nil), nil
	case "yaw":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevIMU, protocol.CmdIMUReadYaw, seq, nil), nil
	case "reset-yaw":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevIMU, protocol.CmdIMUResetYaw, seq, nil), nil
	default:
		return protocol.Packet{}, fmt.Errorf("未知命令 %q", cmd)
	}
}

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
