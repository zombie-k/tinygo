# 故障排查速查

完整表格见 `docs/hardware.md` §14 与 `docs/implementation.md` §12。
排查前先确认：已 `arm`、`level>0`、无 `failsafe`、电池/共地正常。

## PS2 失联

- 现象：行驶中突然停车，OLED `P:`/`PS2:` 或原因行显示 `PS2Lost`。
- 原因：连续 3 次快速读失败（约 150ms）；供电/振动/接线/接收器模式。
- 处理：重新插好接收器并按 START（非 Link）；查看 3.3V/晶振/DAT 上拉。
  `StopOnLinkLoss=true`（默认）会同时 disarm；恢复后**不会自动 arm**。
- 从未连接过的手柄不触发 failsafe，只保持 DISARMED 并每秒重试配置。

## I2C 死锁 / 总线挂死

- 现象：OLED 冻结、舵机不响应、主环卡住。
- 原因：SDA/SCL 被拉低、器件未供电、缺上拉、线太长/干扰、未共地。
- 处理：断电重启；查 3.3V/共地/4.7k 上拉；缩短线；必要时把 I2C 降到
  100kHz（改 `hardware.go` 的 `Frequency` 并重新构建）。OLED 整帧 DMA
  约 23ms；DMA 在途时所有其他 I2C 事务必须被 `hw.i2cBusy()` 跳过。若
  启动后 100ms 仍未完成会 abort 并回退阻塞；重新烧录后若 Init 失败，先看
  `oled.RecoverI2C` 是否已在上电时执行，检查 SDA/SCL 上拉与共地。

## OLED 不亮 / 花屏

- 全黑：地址应为 `0x3C`；查 PB6/PB7、上拉、初始化；连续 5 次整帧发送
  失败后固件会关闭显示（`displayOK=false`），主环继续运行。
- 局部花屏/撕裂：整帧 DMA 在传输中属正常瞬态；不要在主控制路径 `Wait()`。
  每 250ms 重绘、50ms 最小刷新间隔；DMA 忙时丢帧。
- 显示更新很慢：DMA 初始化失败会回退阻塞 I²C（约 23ms/帧），检查 DMA1
  Channel6 是否被占用、I2C1 是否正确配置。

## 超声无回波 / 距离异常

- 现象：距离一直 `--` 或遥测 `0xFFFF`。
- 检查：启动日志 DWT 是否启用；Trig=PB10、Echo=PB11；5V 与共地；目标是否
  超出 4m 或吸音。
- 行为：无效回波不覆盖最近有效距离，有效窗 150ms（3×50ms）；Auto 扫描
  无效扇区记 999mm。`Take()` 在关中断临界区内单次消费（exactly-once），
  每 50ms 先取上次再触发下一次。
- DWT 解锁写 `DWT_LAR=0xE0001FB0`；Cortex-M3 通常不实现 LAR，写入被忽略
  属正常，失败只降级 PS2/超声时序。

## 舵机堵转 / 发热

- 现象：舵机嗡嗡响、电流大、5V/3.3V 跌落甚至复位。
- 原因：机械端点顶死、trim 过头、连杆卡住、舵机从 MCU 3.3V 取电。
- 处理：立即断电；调 `Servo.TrimNs`（10–20µs 步长）或装正舵机臂；不要
  改 `Min/MaxPulseNs` 硬顶；舵机必须用 5V 独立供电并共地。

## Arcade Flash 余量

- 现状：Arcade 34,420B / 63,000B，余量 28,580B（AkeMan 37,940B，余量
  25,060B）。两车 bss 均 4,312B；OLED `Device` 约 2.1KB 在堆上，实际
  RAM 估算约 6.4KB。两车都用固定 `time.Sleep` 10ms 网格。
- 每次构建仍用 `-size short` 对照预算；新增字符串/抽象/日志前先估算。

## 上电 panic / 驱动构造失败

- 编码器：驱动只接受 TIM1=PA8/PA9、TIM2=PA0/PA1（可交换）、
  TIM3=PA6/PA7、TIM4=PB6/PB7；引脚不匹配会启动 panic，先核对
  `firmware/internal/board` 与接线。
- 电机：TB6612 在 PWM `Configure` 或 `Channel` 失败时启动 panic；查
  PB8/PB9 是否属于 TIM4、PWM 初始化是否成功、STBY 是否高。
- 速度环：若上电即堵转锁存，先确认 `EncoderSign`、`MaxPulses`、轮子是否
  被架起；`closedloop 0` 可先退回开环。
- PS2：手柄类型按 `DS2_*` 原始编码映射；Arcade 分 `ps2Present`/`ps2OK`/
  失败计数，连续 3 次坏包才拆本地 presence 并允许 ≤1 次/秒重连。

## 其他快速定位

| 现象 | 先查 |
|------|------|
| 电机不转 | 未 arm、level=0、failsafe、IR 限速、电池 |
| 一侧轮反转 | 电机线/方向脚接反；不要只改控制符号 |
| 转向反向/跑偏 | 舵机安装、`TrimNs`、LX 符号 |
| 循迹方向反 | `LineOrder`（AkeMan 看 `E:`、Arcade 看 `Trk:`） |
| Tracking1/2/3 恒 0 | 未关闭 JTAG；确认 `board.DisableJTAG()` |
| 编码器恒 0 | PA6/PA7、PA1/PA0；首个 50ms 增量被丢弃属正常；闭环会因此堵转锁存 |
| Link 一冲一停（旧版） | 最后驱动已锁存到 `LinkTimeoutMs`（默认 500ms）/Stop/模式切换；查主机是否发 `stop` |
| 主机命令 BUSY/UNSUPPORTED | 权限/模式不匹配；Arcade 的 `Steering.*`/`IMU.ResetYaw` 恒 `UNSUPPORTED`；见 `references/protocol.md` |
| PID 返回 BAD_PARAM | 增益越界；每项必须在 `0..10000`（×1000） |
| 随机复位/花屏 | 电机/舵机堵转、电池内阻、未共地；分开供电/加电容 |
