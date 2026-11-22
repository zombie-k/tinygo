package main

import (
	"github.com/zombie-k/tinygo/legacy/pkg/display"
	"github.com/zombie-k/tinygo/legacy/pkg/dwt"
	remote "github.com/zombie-k/tinygo/legacy/pkg/playstation"
	"github.com/zombie-k/tinygo/legacy/pkg/tool"
	"machine"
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
	time.Sleep(time.Second * 1)
	display.RecoverI2C(machine.PB6, machine.PB7)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	servo.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pwm.Configure(machine.PWMConfig{Period: 20_000_000})
	ch, _ = pwm.Channel(servo)

	ps2 := remote.NewPlayStation(clk, sel, cmd, dat)
	uart.Write([]byte("Play Station2 Initialized: CLK->PA5, SEL->PA4, CMD->PA3, DAT->PA2\r\n"))

	time.Sleep(100 * time.Millisecond)
	oled := display.NewOLED(machine.I2C1, 0x3C)

	dwt.Enable()

	ticker := time.NewTicker(50 * time.Millisecond)

	println("正在寻找手柄...")
	for {
		// config_gamepad(压力感应, 震动)
		// 返回值 0 代表成功
		if ps2.ConfigGamepad(false, true) == 0 {
			println("手柄已连接，类型:", ps2.GetControllerType())
			break
		}
		println("未发现手柄，0.5秒后重试...")
		time.Sleep(500 * time.Millisecond)
	}

	for {
		<-ticker.C
		oled.Clear()
		oled.ShowLine(0, "--- SYSTEM DEBUG ---")
		//start = time.Now()
		if ps2.ReadGamepad(false, 0) {
			oled.ShowLine(1, "--- PS2 Connected ---")
			led.Low()
			oled.ShowLine(4, "Joy-Left("+tool.Itoa(int(ps2.Analog(remote.PSS_LX)))+", "+tool.Itoa(int(ps2.Analog(remote.PSS_LY)))+")")
			oled.ShowLine(5, "Joy-Right("+tool.Itoa(int(ps2.Analog(remote.PSS_RX)))+", "+tool.Itoa(int(ps2.Analog(remote.PSS_RY)))+")")
			oled.ShowLine(6, "pwm top:"+tool.Itoa(int(pwm.Top())))
			oled.Display()

		} else {
			oled.ShowLine(1, "-- PS2 Disconnected --")
			oled.Display()
			led.High()
		}
	}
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
