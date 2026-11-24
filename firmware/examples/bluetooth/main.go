// 蓝牙（HC-05 SPP）链路冒烟：UART1 上应答 System.Ping，状态打在 OLED。
//
// 背景：PCB 引脚已满、USB-TTL 未到时，调试依赖 HC-05 接 UART1（与上位机同口）：
//
//	HC-05 TX → PA10（UART1 RX）
//	HC-05 RX → PA9（UART1 TX）
//	共地；模块 VCC 按板子供 5V（勿从 MCU 3.3V 拉大电流）
//
// 上位机侧用 host/bluetooth/btctl.py：配对/绑定 rfcomm 后 link-test 发 Ping。
// 本例只认 Ping；不驱动电机。全面联调请烧 akeman/arcade。
//
//	./firmware/examples/bluetooth/flash.sh
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

var (
	uart *machine.UART
	led  machine.Pin
	disp *oled.Device

	rxBytes  uint32
	pingOK   uint32
	lastPing int64
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	time.Sleep(200 * time.Millisecond)

	led = pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	uart = pins.UART
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	disp = oled.New(machine.I2C1, 0x3C)
	disp.Init()
	show("BT UART1", "wait SPP", "Ping only", "115200")

	var dec protocol.Decoder
	var tx [protocol.MAX_FRAME]byte
	start := time.Now()
	lastUI := start

	for {
		// 读尽 UART；每字节喂协议状态机
		for uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				break
			}
			rxBytes++
			led.Set(!led.Get())
			f, ok := dec.Feed(b)
			if !ok {
				continue
			}
			if f.Type == protocol.TYPE_REQ &&
				f.Dev == protocol.DEV_SYSTEM &&
				f.Cmd == protocol.CMD_SYSTEM_PING {
				rsp := protocol.NewFrame(
					protocol.TYPE_RSP, f.Dev, f.Cmd, f.Seq,
					[]byte{protocol.RESULT_OK},
				)
				n := protocol.Encode(rsp, tx[:])
				if n > 0 {
					_, _ = uart.Write(tx[:n])
				}
				pingOK++
				lastPing = time.Now().Sub(start).Milliseconds()
			}
		}

		now := time.Now()
		if now.Sub(lastUI) >= 200*time.Millisecond {
			lastUI = now
			uptime := now.Sub(start).Seconds()
			l1 := "up=" + textfmt.Itoa(int(uptime)) + "s"
			l2 := "rx=" + textfmt.Itoa(int(rxBytes))
			l3 := "ping=" + textfmt.Itoa(int(pingOK))
			if pingOK > 0 {
				l3 += " @" + textfmt.Itoa(int(lastPing)) + "ms"
			}
			show("BT link", l1, l2, l3)
			_ = disp.FlushAsync()
			disp.WaitIdle()
		}
		time.Sleep(5 * time.Millisecond)
	}
}

func show(a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
}
