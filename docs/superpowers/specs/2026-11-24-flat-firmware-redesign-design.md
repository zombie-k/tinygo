# Design: 扁平共享固件重构

- 日期：2026-11-24（Asia/Shanghai）
- 仓库：`/home/kekys/github/tinygo.bak` 分支 `cursor/tinygo_refactor`
- 状态：按用户选型 B +「继续吧」推进；hardware 取薄层保留（见下）
- 规格审批：用户选 B，并将细节决策交由实现方；本设计记录那些 call

## Intent / Why

claude 拷贝架构过封装、文件过碎、调用链深，难读难测。目标是**共享驱动、摊平结构**，让主循环一眼可读，驱动可单测 + 可烧录验证。

## Goals

1. 双车共享一份驱动与薄车逻辑；每车只保留引脚/标定/主循环差异。
2. 去掉 `control` 十九文件式切分与过厚 `comm` 指挥官。
3. 每个驱动：主机 `go test` 覆盖纯逻辑 + `firmware/examples/<name>` 可 `tinygo flash`。
4. 保持可编译：`tinygo build -target=bluepill` 两车；Flash 预算 ≤63KB。
5. 保留已修行为：无效声呐当阻塞、电机 Calib、PS2/oled/DWT 已测路径。

## Non-goals

- 不引入 RTOS / 新协议栈 / 为封装而写的 interface 树。
- 不保证与 tinygo-claude 目录一一对应。
- 不在本次重做上位机 GUI；协议包可保留 `pkg/protocol`。
- 不清理 `legacy/`、`xiangqian5/` 等历史树。

## Anti-goals

- 再搞一层「框架」把主循环藏起来。
- 每车复制一套 TB6612/PS2/OLED 驱动。

## Constraints

- TinyGo 0.44，target `bluepill`，烧录脚本须清 `CGO_*`。
- 单 10ms 主循环；UART 接收可单独 goroutine。
- 纯逻辑可在主机 `go test`；硬件寄存器代码 `//go:build tinygo`。

## Approaches（已选型）

| 方案 | 摘要 | 结果 |
|------|------|------|
| A 两车几乎独立 | 最扁，流程重复多 | 未选 |
| **B 扁平共享 + 薄车入口** | 驱动共享、结构扁 | **采用** |
| C 只合并现文件 | 框架感仍在 | 否决 |

## 关于 `hardware`（用户提问，实现方 call）

**结论：保留薄 `hw`，不删概念，也不保留 708 行上帝对象。**

合适的部分：

- 把「引脚 → 外设对象」的构造/Init 收拢一处，主循环不堆满 `NewTB6612`/`pca9685.Configure`。
- 设备句柄集中，避免全局变量散落。

不合适的部分（现状）：

- `io.go` 同时做采样分频、PS2 状态机、ApplyDrive 策略、遥测、显示调度，等于第二控制层，和 `control`/`comm` 嵌套。

目标形态：

```
akeman/
  pins.go     # 引脚与标定常量（含 motorCalib）
  hw.go       # 结构体 + Init + 薄 ReadSensors / ApplyMotors / ApplyServos / OLED tick
  main.go     # 10ms：读传感器 → 处理帧 → car.Update → 写执行器 → 遥测/显示
  ui.go       # 只画 framebuffer，不碰 I2C
  uart.go     # 收包 mailbox + 少量命令分发（替代庞大 commander）
```

`hw` **不**解释 Mode/Armed，**不**跑避障；只提供原始读数与执行器写入。

## 目标目录（草案；落地见文末 As-built）

```
firmware/
  driver/            # 原 internal/drivers，上移并扁平（包名单数）
    motor/ ps2/ oled/ dwt/ servo/ sonar/
    line/ encoder/ mpu6050/ i2cbus/
  car/               # 取代 internal/control；按职责多 .go，无深层目录
  comm/              # 协议指挥官（保留，车入口另有薄 uart.go）
  akeman/ arcade/    # 薄入口：main/config/io/ui/uart
  examples/          # 每驱动可烧录例程（另有 oled_demo/bluetooth/servo_ps2）
pkg/protocol/        # 帧编解码保留（已有测试）
```

删除或吸收：旧 `firmware/internal/control` 碎文件布局、重复 OLED 路径
（车用 **仅 oled**；阻塞轮询实现已删）。

## 主循环形状（示意）

```
in := hw.ReadSensors(tick, now)
st.HandleUART(frames, now)      // 武装/模式/遥测开关/急停
out := car.Update(&st, in, cfg) // 纯函数式状态推进
hw.Apply(out)                   // 电机/舵机
hw.Telemetry / hw.OLED
```

## 驱动测试例程要求

| 驱动 | 主机测试 | 烧录例程 |
|------|----------|----------|
| motor | Normalize/Direction/Duty/Calib | examples/motor |
| servo | pulseToTick/夹取 | examples/servo |
| ps2 | 按键边沿纯逻辑（可同包） | examples/ps2 |
| oled | 缓冲/坐标（板级回归为主；DMA 需 TinyGo） | examples/oled、oled_demo |
| sonar/line/encoder/mpu | 纯换算/状态 | 各 examples/* |
| car | state + avoid 全路径 | （整车固件） |

## Builder calls（实现方自定）

1. 包路径用 `firmware/driver` 与 `firmware/car`（去掉 `internal` 一层），examples 可直接导入驱动。
2. 协议留在 `pkg/protocol`，避免再搬一次大测试。
3. Arcade 与 AkeMan 共用 `car`，用 `cfg` 关闭 Auto/IMU/转向舵机。
4. 速度环与避障语义从现测例迁移，不故意改行为（除非测试暴露的明确 bug）。

## Success

- `go test ./firmware/car ./firmware/driver/... ./pkg/protocol` 通过。
- `tinygo build` akeman/arcade + 关键 examples 通过。
- 新人打开 `akeman/main.go` 能在一屏内看懂控制节拍。

## 后续调整（2026-11-24）

- 取消 `hw.go`/`hardware` 类型：改为包级变量 + `io.go` 的 setup/read/apply。
- 闲置根目录与未引用驱动移入 `legacy/`。

## As-built（2026-11-24，以代码为准）

落地与上文「目标目录」草案的差异如下；**canonical 文档与代码优先于本设计稿正文**。

| 草案 | 落地 |
|------|------|
| `firmware/drivers`（复数） | **`firmware/driver`（单数）** |
| `oleddma` + 可能保留旧轮询 `oled` | **仅 `driver/oled`（原 oleddma）**；阻塞轮询 OLED 已删 |
| `ultrasonic` / `tracking` | **`sonar` / `line`** |
| `ps2/buttons` 子包 | **`ButtonState` 嵌入 `PlayStation`**；API：`Down`/`Pressed`/`Released`；`apply` 未导出 |
| `car` 缩成 `state.go`+`avoid.go` | **`car` 按职责多文件**（`mode`/`safety`/`manual`/…），仍扁平无深层目录 |
| `comm` 缩进 `uart.go` | **`firmware/comm` 仍保留**（commander + 测试）；车入口有薄 `uart.go` |
| examples：oleddma/tracking… | `oled`、`oled_demo`、`bluetooth`、`ps2`、`motor`、`sonar`、`line`、`mpu6050`、`servo`、`servo_ps2`、`encoder` |

成功条件对照：`go test` 可主机测包通过；`tinygo build` 两车 + `scripts/build-examples.sh` 通过。
