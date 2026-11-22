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

构建命令：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
```

`-size short` 输出：

```text
   code    data     bss |   flash     ram
  30548    4504    2528 |   35052    7032
```

Flash 35,052 / 65,536 字节（≤ 63,000），RAM 7,032 / 20,480 字节。

#### Flash 降级记录（按设计规格第 11 节）

| 方案 | Flash | 说明 |
|---|---:|---|
| brief 原样（`time.NewTicker`，8 行 OLED） | 65,144 | 超出 63,000 约束 |
| brief + 空 OLED 面板 | 63,352 | 仍超出；说明核心逻辑本身超限 |
| brief + 4 行 OLED，去掉未使用的 `UpdateMeasures` | 63,864 | 仍超出 |
| DWT 10ms 节拍 + 完整 8 行 OLED | 35,052 | 满足约束 |

根因：`time.NewTicker` 会连带链接 `time.Now → Local → tzdata` 及 `reflectlite`/`sync`/`hashmap` 等依赖，约 28KB Flash。现将主循环改为 `pkg/dwt` 周期计数器（10ms，1ms 轮询）驱动的单节拍调度，其余节拍（50/20/100/250ms）和全部功能不变；`dwt.Enable()` 失败时回退为 `time.Sleep(10ms)` 节拍。该项属于第 11 节“删除不可达/冗余依赖”的尺寸优化，不裁剪功能。

arcade 复验（两车独立编译）：

```bash
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

```text
   code    data     bss |   flash     ram
  52820    6196    2568 |   59016    8764
```

## 单元测试

（待填）

## 实车清单

（待填，模板见 Task 17）
