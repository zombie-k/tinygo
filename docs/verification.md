# 验证记录

## 基线（2026-11-22，重构前）

| 固件 | code | data | bss | Flash | RAM |
|---|---:|---:|---:|---:|---:|
| akeman | 56,580 | 6,224 | 2,632 | 62,804 / 65,536 | 8,856 / 20,480 |
| arcade | 51,796 | 6,204 | 2,584 | 58,000 / 65,536 | 8,788 / 20,480 |

构建命令：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

## 重构后阶段记录

### Task 9：arcade 入口重构（2026-11-22）

构建命令：

```bash
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

`-size short` 输出：

```text
   code    data     bss |   flash     ram
  52372    6196    2568 |   58568    8764
```

Flash 58,568 / 65,536 字节，满足 arcade ≤ 62,000 字节的约束。

### Task 9 修复：评审问题（2026-11-22）

修复舵机通道校验、声呐距离过期、Link 停止清理、PID Reset 与 SetTelemetry。

构建命令：

```bash
tinygo build -target=bluepill -size short -o /tmp/arcade_fix.elf ./app/stm32/arcade
```

`-size short` 输出：

```text
   code    data     bss |   flash     ram
  52820    6196    2568 |   59016    8764
```

Flash 59,016 / 65,536 字节（较修复前 +448），满足 arcade ≤ 62,000 字节的约束；RAM 8,764 / 20,480 字节。

### Task 10：akeman 入口重构（2026-11-22）

新增 `app/stm32/akeman/config.go` 与 `main.go`，删除旧入口 `car.go`、`car.go.bak`、`car.go.bak2`。

实测尺寸（bluepill，可复现）：

| 构建 | Flash | RAM | 说明 |
|---|---:|---:|---|
| brief 原样（`time.NewTicker`，8 行 OLED） | 63,752 | — | 评审复测；超出 63,000 约束 |
| DWT 10ms 节拍（Task 10 初版，评审前） | 35,052 | 7,032 | 满足约束 |
| DWT 节拍 + 实时截止 + DWT 失效保护（最终） | 36,924 | 7,032 | 本次复测；≤ 63,000 |
| arcade 复验 | 59,016 | 8,764 | 独立编译；≤ 62,000 |

> Task 10 初版报告中的 65,144 / 63,352 / 63,864 行属于不可复现的中间尝试，已废弃；以上表实测为准。

最终构建命令与输出：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman_fix.elf ./app/stm32/akeman
```

```text
   code    data     bss |   flash     ram
  32420    4504    2528 |   36924    7032
```

Flash 36,924 / 65,536 字节（≤ 63,000），RAM 7,032 / 20,480 字节。

根因：`time.NewTicker` 会连带链接 `time.Now → Local → tzdata` 及 `reflectlite`/`sync`/`hashmap` 等依赖，约 28KB Flash。主循环现由 `pkg/dwt` 周期计数器驱动 10ms 节拍（1ms 轮询），其余节拍（50/20/100/250ms）不变；DWT 不可用或计数停摆时进入最小失效保护循环（停止电机、前轮回中、仅响应 UART Ping/Status/Stop/SetTelemetry 并上报无效距离），不裁剪控制功能。

arcade 复验（两车独立编译）：

```bash
tinygo build -target=bluepill -size short -o /tmp/arcade_check.elf ./app/stm32/arcade
```

```text
   code    data     bss |   flash     ram
  52820    6196    2568 |   59016    8764
```

## 单元测试

（待填）

## 实车清单

（待填，模板见 Task 17）
