# 10 — AkeMan 重写设计

> 对照基线：`09-akeman-feature-inventory.md`  
> 范围：仅 `app/stm32/akeman`（+ 循迹丢线记忆一处共享小改）；**不改** Arcade 驾驶语义。  
> 目标：功能等价、结构可维护、修掉清单中的已知缺陷。

---

## 1. 问题（旧实现）

| 问题 | 后果 |
|------|------|
| `car.go` 上帝文件 + 散落全局 | 模式/硬件/UI/UART 缠在一起 |
| OLED 阻塞刷屏占 I2C | 舵机/MPU 被拖住 |
| UART goroutine 直接写舵机 | 与主环无锁竞态 |
| 避障 FSM 含死状态、扫描过慢 | 难读、反应钝 |
| 坦克转向注释「回正」实际打满 | 行为与文档不符 |
| SELECT / 丢线记忆半成品 | 安全与循迹稳定性差 |
| `ModeConfig` 空壳 | 噪音 |

---

## 2. 架构

```
main.go          启动顺序 + 唯一调度环 (select tickers)
runtime.go       Car 运行时状态（唯一可变真相）
hw.go            引脚别名、外设构造
chassis.go       ready 联锁 + 差速 + 转向舵机（经 i2cbus）
input.go         PS2：模式 / ready / level / SELECT
mode_manual.go   手动
mode_tracker.go  循迹 PID
mode_auto.go     避障 FSM（精简）
ui.go            oleddma 调试屏（可被 Abort）
uart_cmd.go      RX 解析 → 队列；主环应用
```

**原则**

1. **单一写者**：电机/舵机/MPU 只在主环（或 `i2cbus.RunControl`）写。  
2. **控制 > 显示**：舵机/MPU 走 `RunControl`；OLED `FlushAsync`。  
3. **模式互斥**：非当前模式的 handler 直接 return；切模式时 `resetAvoid` + 停车。  
4. **不抽** Arcade 共用的 `UpdateCarState`（语义不同）。

---

## 3. 调度（保留周期，理清职责）

| Ticker | 周期 | 职责 |
|--------|------|------|
| pre-trig | 相对 avoid 提前 47ms | `ultrasonic.Trigger` |
| avoid | 50ms | 读距 + ModeAuto |
| ps2 | 50ms | 输入 + ModeManual |
| tracker | 10ms | ModeTracker |
| ui | 100ms | OLED（遥测 TX 仍关闭） |
| mpu | 100ms | `RunControl` 内 Update |
| uart drain | 每圈末 / ui | 应用挂起舵机命令 |

---

## 4. 行为决策（相对旧代码的变更）

| 项 | 决策 |
|----|------|
| 功能集 | 保留 Manual / Tracker / Auto + 硬件清单中「已接线」项 |
| `ready`/`level` | 默认仍 `false`/`0`（安全）；START 切换；△/× ±10；R1/R2=0 |
| SELECT | **启用**：按下 → `ready=false` 并停车 |
| ModeConfig | **删除** |
| 遥测 TX | **保持关闭** |
| UART 舵机角 | channel=`Uint32`，angle=`Uint16`（与 Arcade 对齐）；入队后主环应用 |
| I2C | 启动 `RecoverI2C`；400kHz；`oleddma` + `i2cbus` |
| 坦克转向 | **前轮回正** + 左右反转（真坦克） |
| 扫描 Settle | **250ms**（旧 500ms 偏钝；常量可调） |
| 死状态 | 去掉 `avoidScanTrigger` / `avoidScanWaitMeas` |
| 丢线记忆 | `tracking.GetErrors` 启用 lastError 外推 |
| 编码器 | 仍仅显示，不做速度闭环（后续可选切片） |
| 航向保持巡航 | 本版不接 Manual/巡航闭环；保留 yaw 结束避障转弯 |

---

## 5. 避障 FSM（精简）

```
Cruise(none) --障--> Stop --> ScanServo --> ScanWait --> Measure
                                                      | (下一角 / 完)
                                                      v
                                                   Choose --> Arc|TankTurn | Turn180 --> Done --> Cruise
```

触发：`0≤dist<350mm` 或 IR 左/右。  
断连 / 切出 Auto：`resetAvoid`。  
结束转弯：时间 **或** MPU yaw（`UseYawToEndAvoidTurn`）。

---

## 6. 文件与备份

- 旧 `car.go` / `avoid.go` → `app/stm32/akeman/_bak/`（带时间戳后缀，不删）  
- 新源码见上表；包仍为 `package main`

---

## 7. 验收

```bash
tinygo build -target=bluepill -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -o /tmp/arcade.elf ./app/stm32/arcade
```

实车切片：① ready/level/Manual ② Tracker ③ Auto+扫描+IR ④ yaw 结束转弯 ⑤ OLED 不拖舵机 ⑥ UART 设角不与主环打架。
