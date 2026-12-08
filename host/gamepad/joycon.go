// Command gamepad 用 Switch/Xbox 手柄在 Offboard 模式下以 20Hz 驱动小车。
//
// 串口默认 /dev/rfcomm0 @115200；使用前必须先用 host/ioctl 进入 Offboard 并
// 武装（ioctl -port /dev/rfcomm0 mode offboard；ioctl ... arm 1）。
// 之后每个 50ms tick 都发一帧 Chassis.SetDrive（摇杆不动也发），固件锁存
// 最后驱动并在 500ms 无新帧时超时停车，因此本程序退出或蓝牙掉线都会自动
// 停车；退出前还会尽力补发 System.Stop。未满足 Link+armed 时固件返回
// NOT_ARMED/UNSUPPORTED，车不会动。
package main

import (
	"flag"
	"fmt"
	"log"
	"math"
	"os"
	"os/signal"
	"syscall"
	"time"

	"github.com/simulatedsimian/joystick"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/transport"
)

const (
	// 轴编号（Switch Joy-Con / Pro Controller / Xbox 一般相同）。
	AXIS_Y = 1 // 左摇杆 Y：前后油门
	AXIS_X = 2 // 右摇杆 X：左右转向

	// DEAD_ZONE 是摇杆回中附近的死区，用来滤掉抖动；小于该值一律映射为 0。
	DEAD_ZONE = 4000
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
	if js.AxisCount() <= AXIS_X {
		log.Fatalf("手柄轴数不足: 需要轴 %d，实际 %d", AXIS_X, js.AxisCount())
	}

	conn, err := transport.Open(*port, *baud, time.Second)
	if err != nil {
		log.Fatalf("无法连接小车 (%s): %v", *port, err)
	}
	defer conn.Close()

	// 小车对每个驱动帧都会回响应。后台持续读掉这些响应，避免主机侧串口
	// 缓冲越积越多；手柄逻辑本身不关心结果码（拒绝原因可用 ioctl 排查）。
	go func() {
		for {
			if _, _, err := conn.Poll(100 * time.Millisecond); err != nil {
				return
			}
		}
	}()

	log.Println("开始控制! 请先用 ioctl 进入 Offboard 并 arm。按 Ctrl+C 退出...")

	// 初值取 1：摇杆回中映射为 0，首轮一般会打印一行初始状态。注意帧是
	// 每 tick 都发的，这两个变量只影响日志是否刷新，不影响控制。
	var lastThrottle, lastTurn int16
	lastThrottle, lastTurn = 1, 1
	sigCh := make(chan os.Signal, 1)
	signal.Notify(sigCh, os.Interrupt, syscall.SIGTERM)
	defer signal.Stop(sigCh)

	ticker := time.NewTicker(50 * time.Millisecond)
	defer ticker.Stop()

loop:
	for {
		select {
		case <-sigCh:
			break loop
		case <-ticker.C:
		}
		state, err := js.Read()
		if err != nil {
			log.Printf("手柄读取错误: %v", err)
			break
		}

		// AxisData 为 int16（-32767..32767），摇杆上推是负值，因此 Y 取反后
		// 再映射为“前进为正”的百分比；X 直接映射为转向。
		throttle := mapping(-int(state.AxisData[AXIS_Y]))
		turn := mapping(int(state.AxisData[AXIS_X]))

		// 每 tick 都发，即使数值未变：固件 Offboard 链路超时是 500ms，“仅变化时发送”
		// 会让车在摇杆保持不动时误判掉线而停车。
		frame := protocol.DriveFrame(conn.NextSeq(), int8(throttle), int8(turn))
		if err := conn.Send(frame); err != nil {
			log.Printf("发送失败: %v", err)
			break
		}
		if throttle != lastThrottle || turn != lastTurn {
			lastThrottle, lastTurn = throttle, turn
			fmt.Printf("\r油门：%-4d 转向：%-4d   ", throttle, turn)
		}
	}

	// 退出前尽力补一帧急停（固件收到后停车并 disarm），短暂等待刷出避免立即 Close 截断。
	_ = conn.Send(protocol.StopFrame(conn.NextSeq()))
	time.Sleep(50 * time.Millisecond)
	fmt.Println()
}

// mapping 把 int 摇杆值映射为 -100..100 的百分比：死区内归零，按满量程
// 32767 线性缩放，结果夹紧到 ±100。
func mapping(val int) int16 {
	if math.Abs(float64(val)) < DEAD_ZONE {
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
