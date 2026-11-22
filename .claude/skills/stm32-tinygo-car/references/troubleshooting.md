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
  100kHz（改 `hardware.go` 的 `Frequency` 并重新构建）。生产路径无 DMA/
  中断刷屏，事务有界（OLED 每页命令 4B + 数据 129B 两次事务，合计 133B；
  PCA 4B、MPU 14B）。

## OLED 不亮 / 花屏

- 全黑：地址应为 `0x3C`；查 PB6/PB7、上拉、初始化；连续 5 次页刷失败后
  固件会关闭显示（`displayOK=false`），主环继续运行。
- 局部花屏：页级刷新跨帧属正常调试现象；降低重绘频率或只刷脏页，不影响
  控制。每 20ms 最多一页、每 250ms 重绘。

## 超声无回波 / 距离异常

- 现象：距离一直 `--` 或遥测 `0xFFFF`。
- 检查：启动日志 DWT 是否启用；Trig=PB10、Echo=PB11；5V 与共地；目标是否
  超出 4m 或吸音。
- 行为：无效回波不覆盖最近有效距离，有效窗 150ms（3×50ms）；Auto 扫描
  无效扇区记 999mm。`Take()` 单次消费，每 50ms 先取上次再触发下一次。

## 舵机堵转 / 发热

- 现象：舵机嗡嗡响、电流大、5V/3.3V 跌落甚至复位。
- 原因：机械端点顶死、trim 过头、连杆卡住、舵机从 MCU 3.3V 取电。
- 处理：立即断电；调 `Servo.TrimNs`（10–20µs 步长）或装正舵机臂；不要
  改 `Min/MaxPulseNs` 硬顶；舵机必须用 5V 独立供电并共地。

## Arcade Flash 余量不足

- 现状：Arcade 62,936B / 63,000B，余量仅 **64B**（AkeMan 34,168B）。
- 每次构建用 `-size short` 对照预算；新增字符串/抽象/日志前先估算。
- OI-10：把 Arcade 的 `time.NewTicker` 改为 AkeMan 的固定 `time.Sleep`
  网格可释放 ticker/zoneinfo 运行时（约 33KB），需实车/构建复测。下一次
  功能变更前必须先做这一步。

## 其他快速定位

| 现象 | 先查 |
|------|------|
| 电机不转 | 未 arm、level=0、failsafe、IR 限速、电池 |
| 一侧轮反转 | 电机线/方向脚接反；不要只改控制符号 |
| 转向反向/跑偏 | 舵机安装、`TrimNs`、LX 符号 |
| 循迹方向反 | `LineOrder`（AkeMan 看 `E:`、Arcade 看 `PIDerr:`） |
| Tracking1/2/3 恒 0 | 未关闭 JTAG；确认 `board.DisableJTAG()` |
| 编码器恒 0 | PA6/PA7、PA1/PA0；AkeMan 首 100ms 增量被丢弃属正常 |
| Link 一冲一停（旧版） | 最后驱动已锁存到 500ms/Stop/模式切换；查主机是否发 `stop` |
| 主机命令 BUSY/UNSUPPORTED | 权限/模式不匹配；见 `references/protocol.md` |
| 随机复位/花屏 | 电机/舵机堵转、电池内阻、未共地；分开供电/加电容 |
