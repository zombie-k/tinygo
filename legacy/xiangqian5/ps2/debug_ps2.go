package main

import (
	"device/arm"
	"machine"
	"runtime/volatile"
	"time"
	"unsafe"
)

// ==========================================
// DWT 高精度延时实现
// ==========================================
const (
	DEM_CR     = 0xE000EDFC
	DWT_CTRL   = 0xE0001000
	DWT_CYCCNT = 0xE0001004
	DWT_LAR    = 0xE000FB00
)

var (
	cyclesPerMicros uint32 = 72
	regCycCnt              = (*volatile.Register32)(unsafe.Pointer(uintptr(DWT_CYCCNT)))
)

func initDWT() {
	lar := (*uint32)(unsafe.Pointer(uintptr(DWT_LAR)))
	*lar = 0xC5ACCE55
	demcr := (*uint32)(unsafe.Pointer(uintptr(DEM_CR)))
	*demcr |= 0x0100000
	dwtCtrl := (*uint32)(unsafe.Pointer(uintptr(DWT_CTRL)))
	*dwtCtrl |= 1
}

func getCycles() uint32 {
	return regCycCnt.Get()
}

func delayUs(us uint32) {
	if us == 0 {
		return
	}
	start := getCycles()
	target := us * cyclesPerMicros
	for getCycles()-start < target {
		arm.Asm("nop")
	}
}

// ==========================================
// PS2 驱动逻辑
// ==========================================
const (
	PSB_SELECT = 0x0001
	PSB_START  = 0x0008
	PSB_BLUE   = 0x4000

	// 针对 PCB 环境和 32 位机优化的时序 (单位: 微秒)
	CTRL_CLK        = 10 // 降低到约 50kHz
	CTRL_CLK_HIGH   = 10
	CTRL_BYTE_DELAY = 10
)

type PS2X struct {
	clk, cmd, att, dat machine.Pin
	PS2data            [21]byte
	buttons            uint16
	last_buttons       uint16
	read_delay         uint32
}

func NewPS2X(clk, cmd, att, dat machine.Pin) *PS2X {
	// 显式打印初始化信息，确保引脚分配正确
	println("NewPS2 Configuration:")
	println("  CLK:", clk)
	println("  CMD:", cmd)
	println("  ATT:", att)
	println("  DAT:", dat)

	clk.Configure(machine.PinConfig{Mode: machine.PinOutput})
	att.Configure(machine.PinConfig{Mode: machine.PinOutput})
	cmd.Configure(machine.PinConfig{Mode: machine.PinOutput})
	dat.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

	p := &PS2X{clk: clk, cmd: cmd, att: att, dat: dat, read_delay: 1}

	p.cmd.High()
	p.clk.High()
	p.att.High()

	delayUs(10000)
	return p
}

func (p *PS2X) _gamepad_shiftinout(b byte) byte {
	var tmp byte = 0
	for i := uint8(0); i < 8; i++ {
		if (b & (1 << i)) != 0 {
			p.cmd.High()
		} else {
			p.cmd.Low()
		}

		p.clk.Low()
		delayUs(CTRL_CLK)

		// 核心采样逻辑
		if p.dat.Get() {
			tmp |= (1 << i)
		}

		p.clk.High()
		delayUs(CTRL_CLK_HIGH)
	}
	p.cmd.High()
	delayUs(CTRL_BYTE_DELAY)
	return tmp
}

func (p *PS2X) dump_packet(motor1 bool, motor2 byte) {
	p.cmd.High()
	p.clk.High()

	// 在拉低 ATT 之前，先打印一下 DAT 的原始状态
	raw := "High"
	if !p.dat.Get() {
		raw = "Low"
	}
	print("DAT Raw Before Packet: ", raw, " | ")

	p.att.Low()
	delayUs(20)

	send := [9]byte{0x01, 0x42, 0, 0, 0, 0, 0, 0, 0}
	if motor1 {
		send[3] = 0xFF
	}
	send[4] = motor2

	print("Send: [ ")
	for i := 0; i < 9; i++ {
		p.PS2data[i] = p._gamepad_shiftinout(send[i])
		print(hex(send[i]), " ")
	}
	print("] Recv: [ ")
	for i := 0; i < 9; i++ {
		print(hex(p.PS2data[i]), " ")
	}
	println("]")

	p.att.High()
}

func hex(b byte) string {
	const table = "0123456789ABCDEF"
	return string([]byte{table[b>>4], table[b&0x0F]})
}

func main() {
	initDWT()

	// 确认 PA2-PA5 的物理引脚
	clk := machine.PA5
	att := machine.PA4
	cmd := machine.PA3
	dat := machine.PA2

	// 修正这里：参数顺序必须是 clk, cmd, att, dat
	// 原本是 NewPS2X(clk, att, cmd, dat)，导致 cmd 和 att 颠倒了
	ps2 := NewPS2X(clk, cmd, att, dat)

	println("Starting Full Packet Diagnosis...")

	for {
		ps2.dump_packet(false, 0)

		id := ps2.PS2data[1]
		if id != 0xFF && id != 0x00 {
			print("Valid Signal! ID: ")
			println(hex(id))
		}

		time.Sleep(1 * time.Second)
	}
}
