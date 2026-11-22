package main

import (
	"device/stm32"
	"time"
)

func main() {
	// --- 寄存器级点灯 (绕过 machine 包初始化) ---

	// 1. 开启 Port C 时钟 (RCC_APB2ENR bit 4)
	// 使用 SetBits 是安全的，它只置位指定的位
	stm32.RCC.APB2ENR.SetBits(stm32.RCC_APB2ENR_IOPCEN)

	// 2. 配置 PC13 为通用推挽输出, 2MHz
	// PC13 在 CRH 寄存器控制 (Bits 23:20)

	// 第一步：读取当前寄存器值
	crh := stm32.GPIOC.CRH.Get()

	// 第二步：清除 PC13 原有的配置 (清零 20-23 位)
	// 0xF << 20 生成掩码 00F00000，取反后与原值进行 AND 操作
	crh &= ^(uint32(0xF) << 20)

	// 第三步：设置新模式
	// Output 2MHz (MODE=10), Push-Pull (CNF=00) -> 二进制 0010 = 0x2
	crh |= (uint32(0x2) << 20)

	// 第四步：写回寄存器
	stm32.GPIOC.CRH.Set(crh)

	// 3. 死循环闪烁
	for {
		// Bit Reset Register (BRR): 写 1 清零 -> LED 亮 (PC13 低电平有效)
		stm32.GPIOC.BRR.Set(1 << 13)

		// 纯 CPU 延时
		delay(200000)

		// Bit Set Reset Register (BSRR): 写 1 置位 -> LED 灭
		stm32.GPIOC.BSRR.Set(1 << 13)

		delay(200000)
	}
}

// 简单的空循环延时
func delay(iter int) {
	for i := 0; i < iter; i++ {
		// 读一下寄存器防止空循环被编译器优化掉
		_ = stm32.GPIOC.IDR.Get()
	}
}

// 占位引用，防止 time 包被移除导致可能存在的编译脚本报错
var _ = time.Second
