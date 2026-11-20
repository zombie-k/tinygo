// Package oleddma 提供 STM32F103 上 SSD1306（128×64，I2C）的 DMA + 双缓冲刷屏。
//
// 设计要点（相对 sensor/display/oled.go 的修复）：
//   - 寻址命令用阻塞 I2C + 控制字节 0x00，与像素数据分离；
//   - DMA 只发送「0x40 + 1024 显存」，不把命令混进数据流；
//   - 两帧帧缓冲各带 0x40 头，刷新时零拷贝 DMA 源；
//   - DMA1 Channel6（I2C1_TX）+ 传输完成中断发 STOP。
//
// 与 PCA9685/MPU 共用 I2C1 时：FlushAsync 期间勿发起其他 I2C 事务，或先 WaitIdle()。
//
// 非 stm32f103 构建下 Flush* 退化为阻塞 I2C（便于宿主机语法检查）。
package oleddma
