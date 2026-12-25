# `targets/` — TinyGo STM32F103 目标与链接脚本配置

## 1. 职责边界

- **负责**：为 STM32F103C8T6（64 KB Flash / 20 KB SRAM）双车生产固件提供定制 TinyGo 目标描述与链接脚本，精确约束 MSP 中断栈与主协程栈尺寸。
- **不负责**：通用外设驱动与构建门禁逻辑（归 `firmware/` 与 `scripts/`）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `bluepill-4k.json` | 继承 TinyGo 内建 `bluepill` 目标，设定 `"default-stack-size": 4096` 并指向 `targets/bluepill-4k.ld` |
| `bluepill-4k.ld` | 定义 `FLASH_TEXT`（64K @ `0x08000000`）、`RAM`（20K @ `0x20000000`）与 `_stack_size = 2K`（MSP/ISR 栈），并包含 TinyGo 标准 `targets/arm.ld` |

## 3. 核心数据结构与内存布局归属

| 内存区域 | 容量 | 归属与用途 |
| :--- | ---: | :--- |
| `FLASH_TEXT` | 65,536 B | 程序 `.text`、常量 `.rodata`（含 `const font5x7Data`）与 `.data` 初始映像 |
| `RAM` 静态区 | ~6,176 B | `.data`（1,816 B）+ `.bss`（4,360 B，含静态 `runtime.App` 与单缓冲 OLED 显存） |
| MSP 中断栈 (`_stack_size`) | 2,048 B | 硬件复位、HardFault 与 USART1/DMA1/TIM1/EXTI 中断嵌套栈 |
| 主协程栈 (`default-stack-size`) | 4,096 B | 单协程 `main` / `(*runtime.App).Run`（实测栈帧 `816 B` / `800 B`） |

## 4. 构建配置流

```mermaid
flowchart LR
  Build["scripts/build.sh / flash.sh"] --> JSON["targets/bluepill-4k.json"]
  JSON --> Base["TinyGo 内建 bluepill 定义"]
  JSON --> LD["targets/bluepill-4k.ld (_stack_size=2K)"]
  LD --> ELF["akeman.elf / arcade.elf"]
```

## 5. 对外接口与关键不变量

- 生产固件（`firmware/app/akeman`、`firmware/app/arcade`）编译时**必须**传入 `-target=./targets/bluepill-4k.json`。
- 因固件采用单协程模型（零后台协程栈），4 KB 主协程栈 + 2 KB MSP 栈合计仅占 6 KB，搭配 ~6.2 KB 静态 RAM 后留有 ~8 KB 运行时余量。
- 严禁在 `bluepill-4k.json` 或 `bluepill-4k.ld` 中使用越出仓库根目录的相对路径。

## 6. 构建、测试与关联文档

```bash
# 通过 build.sh 自动使用 targets/bluepill-4k.json 编译双车并校验预算
./scripts/build.sh
```

- 硬件内存与定时器约束：[docs/hardware.md](../docs/hardware.md)
- Flash / RAM / 栈帧实测台账：[docs/verification.md](../docs/verification.md)
