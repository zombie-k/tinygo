package uart

import (
	"fmt"
	"github.com/zombie-k/tinygo/protocol"
	"go.bug.st/serial"
	"log"
	"time"
)

type SerialReceiver struct {
	PortName string
	BaudRate int
	outChan  chan [protocol.PayloadSize]byte
	done     chan struct{}
}

func NewSerialReceiver(portName string, baudRate int) *SerialReceiver {
	return &SerialReceiver{
		PortName: portName,
		BaudRate: baudRate,
		outChan:  make(chan [protocol.PayloadSize]byte, 100),
		done:     make(chan struct{}),
	}
}

func (r *SerialReceiver) Start() (<-chan [protocol.PayloadSize]byte, error) {
	mode := &serial.Mode{BaudRate: r.BaudRate}
	port, err := serial.Open(r.PortName, mode)
	if err != nil {
		return nil, fmt.Errorf("打开串口失败: %w", err)
	}
	log.Printf("开始监听串口: %s, 波特率: %d", r.PortName, r.BaudRate)

	go r.readLoop(port)

	return r.outChan, nil
}

func (r *SerialReceiver) Stop() {
	close(r.done)
}

func (r *SerialReceiver) readLoop(port serial.Port) {
	defer port.Close()
	defer close(r.outChan)

	buf := make([]byte, 0, 1024)
	tmp := make([]byte, 128)

	for {
		select {
		case <-r.done:
			return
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

		for len(buf) >= protocol.PacketLen {
			if buf[0] != protocol.Magic0 || (buf[1] != protocol.Magic1 && buf[1] != protocol.Magic1Resp && buf[1] != protocol.Magic1Err) {
				buf = buf[1:]
				continue
			}
			if buf[protocol.PacketLen-1] != protocol.EOF {
				buf = buf[1:]
				continue
			}
			packet := buf[:protocol.PacketLen]
			var payload [protocol.PayloadSize]byte
			copy(payload[:], packet[4:4+protocol.PayloadSize])
			select {
			case r.outChan <- payload:
			default:
				<-r.outChan
				r.outChan <- payload
			}
			buf = buf[protocol.PacketLen:]
		}
		if len(buf) > 4096 {
			newBuf := make([]byte, len(buf))
			copy(newBuf, buf)
			buf = newBuf
		}
	}
}
