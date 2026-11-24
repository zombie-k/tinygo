// Package oled：STM32F103 上 SSD1306（128×64，I2C）的 DMA + 双缓冲刷屏。
//
// # 先读原理
//
// 字节含义、控制字节 0x00/0x40、显存布局、Init 命令、DMA 时序：
//
//	firmware/drivers/oled/PROTOCOL.md
//
// # 一句话流程
//
//  1. 用控制字节 0x00 发「设窗口」等短命令（CPU 阻塞 I2C，很快）；
//  2. 用 DMA 连续发 [0x40 + 1024 像素]（CPU 可去干别的）；
//  3. 舵机/MPU 要总线时 AbortDMA（显示最低优先级）。
//
// 非 stm32f103 下 Flush 退化为阻塞 Tx，便于语法检查。
package oled
