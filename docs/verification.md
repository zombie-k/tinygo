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

## 单元测试

（待填）

## 实车清单

（待填，模板见 Task 17）
