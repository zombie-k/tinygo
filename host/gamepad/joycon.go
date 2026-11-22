// Command gamepad drives a car in Link mode from a joystick.
//
// Enter Link and arm with host/ioctl first:
//
//	ioctl -port /dev/rfcomm0 mode link
//	ioctl -port /dev/rfcomm0 arm 1
//
// The gamepad then sends Chassis.SetDrive at 20 Hz; the car's 500 ms link
// timeout stops it if this program exits or the Bluetooth link drops.
package main

import (
	"flag"
	"fmt"
	"log"
	"math"
	"time"

	"github.com/simulatedsimian/joystick"
	"github.com/zombie-k/tinygo/host/internal/link"
)

const (
	// Axis IDs (Switch Joy-Con / Pro Controller / Xbox usually match).
	AxisY = 1 // left stick Y: forward/back
	AxisX = 2 // right stick X: turn

	// DeadZone rejects stick jitter around center.
	DeadZone = 4000
)

func main() {
	port := flag.String("port", "/dev/rfcomm0", "serial port")
	baud := flag.Int("baud", 115200, "baud rate")
	flag.Parse()

	js, err := joystick.Open(0)
	if err != nil {
		log.Fatalf("未找到手柄: %v\n请先在系统蓝牙设置中配对并连接 Switch/Xbox 手柄。", err)
	}
	defer js.Close()
	log.Printf("已连接手柄: %s", js.Name())
	log.Printf("轴数: %d, 按键数: %d", js.AxisCount(), js.ButtonCount())
	if js.AxisCount() <= AxisX {
		log.Fatalf("手柄轴数不足: 需要轴 %d，实际 %d", AxisX, js.AxisCount())
	}

	conn, err := link.Open(*port, *baud, time.Second)
	if err != nil {
		log.Fatalf("无法连接小车 (%s): %v", *port, err)
	}
	defer conn.Close()

	// The car replies to every drive frame. Read and discard those replies so
	// the host-side serial buffer never backs up; the gamepad ignores them.
	go func() {
		for {
			if _, _, err := conn.Poll(100 * time.Millisecond); err != nil {
				return
			}
		}
	}()

	log.Println("开始控制! 请先用 ioctl 进入 Link 并 arm。按 Ctrl+C 退出...")

	var lastThrottle, lastTurn int16
	lastThrottle, lastTurn = 1, 1 // force the first frame
	ticker := time.NewTicker(50 * time.Millisecond)
	defer ticker.Stop()

	for range ticker.C {
		state, err := js.Read()
		if err != nil {
			log.Printf("手柄读取错误: %v", err)
			break
		}

		// state.AxisData is int16 (-32767..32767). Stick up is negative.
		throttle := mapping(-int(state.AxisData[AxisY]))
		turn := mapping(int(state.AxisData[AxisX]))

		// Send every tick, even unchanged: the car's Link timeout is 500ms,
		// so a "send only on change" scheme would stop the car while idle.
		frame := link.DriveFrame(conn.NextSeq(), int8(throttle), int8(turn))
		if err := conn.Send(frame); err != nil {
			log.Printf("发送失败: %v", err)
			break
		}
		if throttle != lastThrottle || turn != lastTurn {
			lastThrottle, lastTurn = throttle, turn
			log.Printf("\r油门：%-4d 转向：%-4d   ", throttle, turn)
		}
	}

	// Best effort: stop and disarm before leaving.
	_ = conn.Send(link.StopFrame(conn.NextSeq()))
	fmt.Println()
}

func mapping(val int) int16 {
	if math.Abs(float64(val)) < DeadZone {
		return 0
	}

	const MaxAxis = 32767.0
	res := int16(float64(val) / MaxAxis * 100)

	if res > 100 {
		res = 100
	}
	if res < -100 {
		res = -100
	}
	return res
}
