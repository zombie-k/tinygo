package gamepad

import (
	"encoding/binary"
	"github.com/simulatedsimian/joystick"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"go.bug.st/serial"
	"log"
	"math"
	"time"
)

const (
	PortName = "/dev/rfcomm0"
	BaudRate = 115200

	// 手柄轴 ID (Switch Joy-Con / Pro Controller / Xbox 通常如下)
	AxisY = 1 // 左摇杆 Y轴 (通常控制前后)
	AxisX = 2 // 右摇杆 X轴 (通常控制转向，或者用 0 左摇杆 X轴)

	// 死区 (防止摇杆回中时微小抖动)
	DeadZone = 4000
)

func main() {
	// 1. 连接手柄
	// Open(0) 打开第一个发现的手柄
	js, err := joystick.Open(0)
	if err != nil {
		log.Fatalf("未找到手柄: %v\n请先在系统蓝牙设置中配对并连接 Switch/Xbox 手柄。", err)
	}
	defer js.Close()

	log.Printf("已连接手柄: %s\n", js.Name())
	log.Printf("轴数: %d, 按键数: %d\n", js.AxisCount(), js.ButtonCount())

	// 2. 连接串口 (小车)
	mode := &serial.Mode{BaudRate: BaudRate}
	port, err := serial.Open(PortName, mode)
	if err != nil {
		log.Fatalf("无法连接小车 (%s): %v", PortName, err)
	}
	defer port.Close()

	log.Println("开始控制! 按 Ctrl+C 退出...")

	var lastThrottle, lastTurn int16

	// 3. 主循环 (20Hz / 50ms)
	ticker := time.NewTicker(50 * time.Millisecond)

	for {
		<-ticker.C
		// 读取手柄状态
		state, err := js.Read()
		if err != nil {
			log.Printf("手柄读取错误: %v", err)
			break
		}
		// --- 摇杆数据映射 ---
		// state.AxisData 返回的是 int16 (-32767 ~ 32767)
		rawY := state.AxisData[AxisY]
		rawX := state.AxisData[AxisX]

		// 1. 处理 Y 轴 (油门)
		// 注意: 摇杆推上去通常是负数，拉下来是正数，所以要取反
		// Switch Pro/Xbox: Up=-32767, Down=32767
		throttle := mapping(-rawY)

		// 2. 处理 X 轴 (转向)
		// Right=32767, Left=-32767
		turn := mapping(rawX)

		if throttle != lastThrottle || turn != lastTurn {
			// send
			sendArcadeCommand(port, throttle, turn)

			lastThrottle = throttle
			lastTurn = turn
			log.Printf("\r油门：%-4d 转向：%-4d   ", throttle, turn)
		}
	}
}

func sendArcadeCommand(uart serial.Port, throttle, turn int16) {
	pkt := make([]byte, ioctrl.PacketLen)

	pkt[0] = ioctrl.Magic0
	pkt[1] = ioctrl.Magic1
	pkt[2] = ioctrl.DevMotor
	pkt[3] = ioctrl.MotorCmdSetArcadeDrive
	binary.BigEndian.PutUint16(pkt[4:6], uint16(throttle))
	binary.BigEndian.PutUint16(pkt[6:8], uint16(turn))
	pkt[ioctrl.PacketLen-2] = checksum(pkt)
	pkt[ioctrl.PacketLen-1] = ioctrl.EOF
	_, err := uart.Write(pkt)
	if err != nil {
		//log.Fatal(err)
	}
	time.Sleep(time.Millisecond * 10)
	log.Printf("send packet: %b", pkt)
}

func mapping(val int) int16 {
	if int(math.Abs(float64(val))) < DeadZone {
		return 0
	}

	const MaxAxis = 32767.0
	res := int16(float64(val) / MaxAxis * 100)

	// 限幅
	if res > 100 {
		res = 100
	}
	if res < -100 {
		res = -100
	}

	return res
}

func checksum(pkt []byte) byte {
	var xor byte
	for i := 2; i < ioctrl.PacketLen-2; i++ {
		xor ^= pkt[i]
	}
	return xor
}
