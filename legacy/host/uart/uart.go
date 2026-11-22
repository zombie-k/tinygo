package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/legacy/pkg/uart"
	"log"
	"os"
	"os/signal"
	"syscall"
)

const (
	PortName = "/dev/rfcomm0"
	//PortName = "/dev/serial0"
	//PortName = "/dev/ttyUSB0"
	BaudRate = 115200
)

func main() {
	log.SetFlags(log.Ltime | log.Lmicroseconds)
	rec := uart.NewSerialReceiver(PortName, BaudRate)
	payload, err := rec.Start()
	if err != nil {
		log.Fatal(err)
	}

	sig := make(chan os.Signal, 1)
	signal.Notify(sig, syscall.SIGINT, syscall.SIGTERM, syscall.SIGKILL, syscall.SIGQUIT)

	for {
		select {
		case <-sig:
			rec.Stop()
			return
		case data := <-payload:
			parsePayload(data)
		}
	}

}

func parsePayload(pl [16]byte) {
	d1 := binary.BigEndian.Uint16(pl[0:2])
	d2 := binary.BigEndian.Uint16(pl[2:4])
	d3 := binary.BigEndian.Uint16(pl[4:6])
	d4 := binary.BigEndian.Uint16(pl[6:8])

	mask := binary.BigEndian.Uint32(pl[8:12])
	// res := binary.BigEndian.Uint32(pl[12:16])

	// 解析位
	irLeft := (mask & (1 << 0)) != 0
	irRight := (mask & (1 << 1)) != 0

	log.Printf("meas1:%d meas2:%d meas3:%d meas4:%d ir_l:%v ir_r:%v | %b\n",
		d1, d2, d3, d4, irLeft, irRight, pl)
}
