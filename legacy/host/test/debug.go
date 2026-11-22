package main

import (
	"fmt"
	"log"
	"time"

	"go.bug.st/serial"
)

// 配置区域
const (
	PortName = "/dev/ttyUSB0" // 如果是蓝牙请改为 /dev/rfcomm0
	BaudRate = 115200
)

func main() {
	mode := &serial.Mode{
		BaudRate: BaudRate,
		DataBits: 8,
		Parity:   serial.NoParity,
		StopBits: serial.OneStopBit,
	}

	// 打开串口
	port, err := serial.Open(PortName, mode)
	if err != nil {
		log.Fatalf("打开串口失败: %v\n请检查: 1.设备是否存在 2.是否需要sudo 3.端口号是否正确", err)
	}
	defer port.Close()

	// 设置读取超时 (非常重要，防止 Read 永久阻塞或CPU空转)
	// 这里的超时决定了 Read 多久返回一次 0
	port.SetReadTimeout(100 * time.Millisecond)

	fmt.Printf("正在监听 %s @ %d ... (Ctrl+C 退出)\n", PortName, BaudRate)
	fmt.Println("--------------------------------------------------")

	buf := make([]byte, 1024)

	for {
		n, err := port.Read(buf)
		if err != nil {
			log.Printf("读取错误: %v", err)
			time.Sleep(1 * time.Second)
			continue
		}

		// [关键修复] 只有当 n > 0 时才打印
		if n > 0 {
			data := buf[:n]

			// 打印 Hex 格式 (查看原始字节)
			fmt.Printf("[Hex]: ")
			for _, b := range data {
				fmt.Printf("%02X ", b)
			}

			// 打印 文本 格式 (查看是否有可读信息)
			// 将不可见字符替换为 '.'
			fmt.Printf("\n[Str]: ")
			for _, b := range data {
				if b >= 32 && b <= 126 {
					fmt.Printf("%c", b)
				} else {
					fmt.Printf(".")
				}
			}
			fmt.Println("\n--------------------------------------------------")
		}

		// 如果 n == 0，说明超时了没数据，直接进行下一轮，不要打印任何东西
	}
}
