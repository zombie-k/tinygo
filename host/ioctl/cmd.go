package main

import (
	"encoding/binary"
	"flag"
	"fmt"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"go.bug.st/serial"
	"log"
	"time"
)

const (
	//PortName = "/dev/serial0"
	//PortName = "/dev/ttyUSB0"
	PortName = "/dev/rfcomm0"
	BaudRate = 115200
)

var (
	left  int
	right int
	stop  bool
	angle int

	uart serial.Port
)

func init() {
	flag.IntVar(&left, "l", 65535, "left of motor")
	flag.IntVar(&right, "r", 65535, "right of motor")
	flag.BoolVar(&stop, "s", false, "stop")
	flag.IntVar(&angle, "a", 90, "angle of servo")
}

func main() {
	flag.Parse()

	var err error
	uart, err = serial.Open(PortName, &serial.Mode{BaudRate: BaudRate})
	if err != nil {
		panic(err)
	}
	defer uart.Close()

	//go readLoop(uartPortName)
	//sendServo()
	sendMotor()
}

func sendMotor() {
	buf := make([]byte, ioctrl.PacketLen)
	buf[0] = ioctrl.Magic0
	buf[1] = ioctrl.Magic1
	buf[2] = ioctrl.DevMotor
	buf[3] = ioctrl.MotorCmdSetSpeed
	binary.BigEndian.PutUint16(buf[4:6], uint16(left))
	binary.BigEndian.PutUint16(buf[6:8], uint16(right))
	buf[ioctrl.PacketLen-2] = checksum(buf[:])
	buf[ioctrl.PacketLen-1] = ioctrl.EOF

	if stop {
		buf[3] = ioctrl.MotorCmdStop
		binary.BigEndian.PutUint16(buf[4:6], 0)
		binary.BigEndian.PutUint16(buf[6:8], 0)
		buf[ioctrl.PacketLen-2] = checksum(buf[:])
	}
	fmt.Printf("stop:%v, %0b\n", stop, buf)

	n, err := uart.Write(buf)
	if err != nil {
		log.Fatal(err)
	}
	fmt.Printf("Sent %d bytes.\n", n)

	// [核心修复] 必须等待！
	// 蓝牙传输有延迟，如果发完马上退出，数据会被截断
	// 1秒足够发送完毕并让对方接收
	fmt.Println("Waiting for transmission...")
	time.Sleep(10 * time.Millisecond)

	fmt.Println("Done.")
}

func sendServo() {
	buf := make([]byte, ioctrl.PacketLen)
	buf[0] = ioctrl.Magic0
	buf[1] = ioctrl.Magic1
	buf[2] = ioctrl.DevServo
	buf[3] = ioctrl.ServoCmdSetAngle
	binary.BigEndian.PutUint16(buf[4:6], uint16(0))
	binary.BigEndian.PutUint16(buf[6:8], uint16(angle))
	buf[ioctrl.PacketLen-2] = checksum(buf[:])
	buf[ioctrl.PacketLen-1] = ioctrl.EOF

	n, err := uart.Write(buf)
	if err != nil {
		log.Fatal(err)
	}
	fmt.Printf("Sent %d bytes.\n", n)

	// [核心修复] 必须等待！
	// 蓝牙传输有延迟，如果发完马上退出，数据会被截断
	// 1秒足够发送完毕并让对方接收
	fmt.Println("Waiting for transmission...")
	time.Sleep(10 * time.Millisecond)

	fmt.Println("Done.")
}

func readLoop(port serial.Port) {
	defer port.Close()

	buf := make([]byte, 0, 1024)
	tmp := make([]byte, 128)

	for {
		select {
		default:
		}

		n, err := port.Read(tmp)
		if err != nil {
			log.Printf("串口读取错误: %v (重试中...)", err)
			time.Sleep(100 * time.Millisecond)
			continue
		}
		if n == 0 {
			time.Sleep(100 * time.Millisecond)
			continue
		}
		buf = append(buf, tmp[:n]...)
		fmt.Println(string(buf))

	}
}

func checksum(pkt []byte) byte {
	var xor byte
	for i := 2; i < ioctrl.PacketLen-2; i++ {
		xor ^= pkt[i]
	}
	return xor
}
