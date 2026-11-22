package main

import (
	"github.com/zombie-k/tinygo/legacy/pkg/display"
	"github.com/zombie-k/tinygo/legacy/pkg/dwt"
	remote "github.com/zombie-k/tinygo/legacy/pkg/remote"
	"github.com/zombie-k/tinygo/legacy/pkg/tool"
	"machine"
	"strconv"
	"time"
)

// 定义脉冲范围 (单位: 纳秒)
const (
	MinPulseNs = 544 * 1000   // 0.5ms -> 0度
	MaxPulseNs = 2500 * 1000  // 2.5ms -> 180度
	PeriodNs   = 20000 * 1000 // 20ms 周期 (50Hz)
)

var (
	uart = machine.UART1
	led  = machine.LED

	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2

	servo = machine.PA8
	pwm   = machine.TIM1
	ch    uint8
)

var (
	//a         = PeriodNs * 2.5 / 180
	StepPulse = 50000
)

var buf [128]byte

func main() {
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	display.RecoverI2C(machine.PA6, machine.PA7)
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
	oled := display.NewOLED(machine.I2C1, 0x3C)
	servo.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pwm.Configure(machine.PWMConfig{Period: 20_000_000})
	ch, _ = pwm.Channel(servo)

	time.Sleep(time.Second * 2)
	uart.Write([]byte("\r\n=== PS2 Controller Debug Tool ===\r\n"))
	uart.Write([]byte("Wiring: CLK->PB1, CMD->PB0, SEL->PA7, DAT->PA6\r\n"))
	dwt.Enable()

	ps2 := remote.NewPS2(clk, cmd, sel, dat)
	uart.Write([]byte("Driver Initialized. Starting Poll Loop...\r\n"))

	ticker := time.NewTicker(50 * time.Millisecond)

	//start := time.Now()
	for {
		<-ticker.C
		oled.Clear()
		oled.ShowLine(0, "--- SYSTEM DEBUG ---")
		//start = time.Now()
		if !ps2.Poll() {
			oled.ShowLine(1, "-- PS2 Disconnected --")
			oled.ShowLine(6, strconv.Itoa(int(ps2.LastID()))+" s:"+strconv.Itoa(int(ps2.LastStatus())))
			oled.Display()
			//uart.Write([]byte("POLL disconnected.===============================\r\n"))
			led.High()
			continue
		}
		oled.ShowLine(1, "--- PS2 Connected ---")
		//cost1 := time.Since(start).Microseconds()
		//led.Set(!led.Get())
		led.Low()

		oled.ShowLine(4, "Joy-Left("+tool.Itoa(int(ps2.LX()))+", "+tool.Itoa(int(ps2.LY()))+")")
		oled.ShowLine(5, "Joy-Right("+tool.Itoa(int(ps2.RX()))+", "+tool.Itoa(int(ps2.RY()))+")")
		oled.ShowLine(6, "pwm top:"+tool.Itoa(int(pwm.Top())))

		oled.Display()

	}
}

func printStatus(lx, ly int) {
	out := buf[:0] // 重置

	out = append(out, "Joy: "...)
	out = strconv.AppendInt(out, int64(lx), 10) // 直接写进 buf
	out = append(out, ", "...)
	out = strconv.AppendInt(out, int64(ly), 10)
	out = append(out, "\r\n"...)

	uart.Write(out)
}

func setServoAngle(tick int) {
	if tick < 0 {
		tick = 0
	}
	if tick > 255 {
		tick = 255
	}
	// 线性插值计算目标脉宽
	target := int64(MinPulseNs) + int64(MaxPulseNs-MinPulseNs)*int64(255-tick)/255

	setServoPulse(int(target))
}

func setServoPulse(pulseNs int) {
	if pulseNs > MaxPulseNs {
		pulseNs = MaxPulseNs
	}
	if pulseNs < MinPulseNs {
		pulseNs = MinPulseNs
	}

	// [核心修复] 使用 Top() 计算正确的寄存器值
	// 公式：寄存器值 = (目标脉宽 / 总周期) * 计数器最大值
	// 注意全用 uint64 防止乘法溢出
	top := uint64(pwm.Top())
	val := (uint64(pulseNs) * top) / uint64(PeriodNs)

	// 设置占空比
	pwm.Set(ch, uint32(val))
}
