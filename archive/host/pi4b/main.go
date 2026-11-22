package main

import (
	"bufio"
	"encoding/binary"
	"fmt"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"go.bug.st/serial"
	"log"
	"os"
	"strconv"
	"strings"
)

const PortName = "/dev/serial0"
const BaudRate = 115200

type IOCTLRequest struct {
	DeviceType uint8
	Command    uint8
	Argument   uint32
}

func main() {
	mode := &serial.Mode{
		BaudRate: BaudRate, DataBits: 8, Parity: serial.NoParity, StopBits: serial.OneStopBit,
	}

	uart, err := serial.Open(PortName, mode)
	if err != nil {
		log.Fatalf("打开串口失败: %v", err)
	}
	defer uart.Close()

	log.Printf("E-IOCTL 控制台已启动 (%s)\n", PortName)
	log.Println("命令格式: [dev] [cmd] [arg]")
	log.Println("示例: servo angle 90  -> 控制舵机90度")
	log.Println("示例: servo pulse 1500000 -> 控制脉宽")
	log.Println("示例: motor speed 50  -> 马达50%速度")
	log.Print("> ")

	go func() {
		buf := make([]byte, 128)
		n, err := uart.Read(buf)
		if err != nil {
			return
		}
		if n > 0 {
			log.Printf("\n[STM32]: %s> ", string(buf[:n]))
			buf = buf[:0]
		}
	}()

	scanner := bufio.NewScanner(os.Stdin)
	for scanner.Scan() {
		line := scanner.Text()
		parts := strings.Fields(line)
		if len(parts) < 3 {
			if line == "q" {
				break
			}
			fmt.Println("参数不足: type cmd arg")
			fmt.Print("> ")
			continue
		}

		// 解析命令
		req := parseCommand(parts)

		// 发送 IOCTL 包
		sendIOCTL(uart, req)
	}
}

func sendIOCTL(uart serial.Port, req IOCTLRequest) {
	log.Println(req)
	// [Magic 1] [Dev 1] [Cmd 1] [Arg 4] [Check 1]
	packet := make([]byte, 8)
	packet[0] = ioctrl.Magic1
	packet[1] = req.DeviceType
	packet[2] = req.Command
	binary.BigEndian.PutUint32(packet[3:7], req.Argument)

	var checksum byte
	for i := 0; i < 7; i++ {
		checksum ^= packet[i]
	}
	packet[7] = checksum
	_, err := uart.Write(packet)
	if err != nil {
		log.Println("发送失败:", err)
	}
}

func parseCommand(parts []string) IOCTLRequest {
	req := IOCTLRequest{}

	switch parts[0] {
	case "servo":
		req.DeviceType = ioctrl.DevServo
	case "motor":
		req.DeviceType = ioctrl.DevMotor
	default:
		log.Println("未知设备")
		return req
	}
	// 2. 解析动作
	switch parts[1] {
	case "angle":
		req.Command = ioctrl.ServoCmdSetAngle
	case "pulse":
		req.Command = ioctrl.ServoCmdSetPulse
	case "speed":
		req.Command = ioctrl.MotorCmdSetSpeed
	default:
		fmt.Println("未知命令")
		return req
	}

	// 3. 解析参数
	arg, _ := strconv.Atoi(parts[2])
	req.Argument = uint32(arg)

	return req
}
