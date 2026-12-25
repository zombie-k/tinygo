// Package oled 实现 STM32F103 上 SSD1306（128×64，I2C1）的单缓冲 129B 单页 DMA 驱动。
//
// # 核心设计（根治 I2C1 OLED 饥饿并降低静态/运行时 SRAM）
//
//  1. 按页连续单缓冲：[8]pageFrame，每页由 1 字节控制头 0x40 + 128 字节像素连续排布，
//     总计 1,032 B（较原 2,050 B 双缓冲净省 1,018 B SRAM）；
//  2. 129B 单页 DMA（FlushPageAsync）：在 400 kHz I2C1 下单页物理传输仅需 ~2.90 ms，
//     远小于 20 ms MPU6050 轮询周期，紧接 MPU 读取后发 1 页即可实现零抢占、零 AbortDMA 完整刷新；
//  3. .rodata 只读字库（const font5x7Data）：475 B 字库驻留 Flash，零 .data RAM 占用；
//  4. 保留完整的 AbortDMA / RecoverI2C / i2cbus 协作锁契约，确保控制事务最高优先级。
//
// 非 stm32f103 目标下 startPageDMA 退化为栈缓冲阻塞 I2C 发送，便于语法与交叉构建检查。
package oled
