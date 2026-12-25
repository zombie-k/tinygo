# `scripts/` — 核心构建、烧录、代码生成与 CI 门禁脚本

## 1. 职责边界

- **负责**：全栈开发与交付的权威自动化入口，包括 Protocol v2/Relay v2 三端代码生成、TinyGo STM32F103 补丁检查与固件编译、SWD/UART 烧录、独立仓库隔离与锁定驱动 SHA-256 核验，以及 12 步全栈测试总门禁。
- **不负责**：离线模型下载、单次评测基准与硬件外设诊断（归 [tools/README.md](../tools/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `_tinygo.sh` | 公共辅助库：清理 CGO 环境污染、校验 TinyGo `TIM1` 节拍补丁、执行 `arm-none-eabi-size` 体积预算红线（63 KB Flash / 12 KB RAM） |
| `build.sh` | 编译 `akeman` / `arcade` 双车 ELF 并强制跑预算门禁；支持 `--examples` 编译 6 个硬件冒烟示例 |
| `flash.sh` | 编译并烧录固件，原生支持 `akeman` / `arcade` 短名与示例路径；默认 ST-Link SWD，加 `--uart [dev] [--unlock]` 走 `stm32flash` |
| `test.sh` | 12 步全栈门禁：`gofmt` → 隔离/SHA-256 → 协议 SSOT → Go 单测/驱动/`-race`/构建/ORT → Python 语法/零 Qt/自检/离屏 Qt 单测 → Voice NLU 132 用例回归 |
| `check-isolation.sh` | 扫描全仓拦截越界 `../` 与宿主机绝对路径，校验 `go.mod`、3 个锁定驱动 + 3 个 OLED 核心文件的金标准 SHA-256 及 OLED 增量优化符号 |
| `gen-protocol.py` | 以 `pkg/protocol/schema.json` 为唯一真相源，生成并校验 Go/Python 三端协议与中继常量及字段顺序 |
| `patch-tinygo-f103-tick.sh` | 修补 TinyGo `runtime_stm32f103.go`，将系统节拍从 `TIM4` 迁至 `TIM1`，避免与电机 20 kHz PWM 冲突 |

## 3. 核心输入与产物归属

| 契约 / 阈值 | 定义位置 | 归属说明 |
| :--- | :--- | :--- |
| 协议与中继真源 | `pkg/protocol/schema.json` | 唯一手工编辑点，禁止手改 `*_gen.*` |
| Flash / RAM 红线 | `_tinygo.sh` | `DEFAULT_MAX_FLASH_BYTES=63000`、`DEFAULT_MAX_RAM_BYTES=12288` |
| 锁定驱动金标准哈希 | `check-isolation.sh` | 内嵌 6 个锁定文件 SHA-256，脱离父仓库仍可独立验收 |

## 4. 门禁执行流

```mermaid
flowchart LR
  S1["1. gofmt"] --> S2["2. check-isolation.sh"]
  S2 --> S3["3. gen-protocol.py --check"]
  S3 --> S4["4-7b. go test / -race / build / ort"]
  S4 --> S5["8-11. py_compile / zero-Qt / offscreen Qt"]
  S5 --> S6["12. eval-voice-nlu.py (132 cases)"]
```

## 5. 对外接口与关键不变量

- 所有脚本通过 `BASH_SOURCE[0]` 动态定位工程根，**零硬编码宿主机路径、零越界 `../`**。
- 任何固件构建前均强制执行 `check_f103_tim1_tick_patch`，防止未打补丁的 TinyGo 静默编出 `TIM4` 冲突固件。
- `test.sh` 步骤 11 自动探测含 PyQt5/PySide6 的 Python 解释器并在 `QT_QPA_PLATFORM=offscreen` 下执行全部桌面测试（0 skip）。

## 6. 构建、测试与关联文档

```bash
./scripts/check-isolation.sh
python3 ./scripts/gen-protocol.py --check
./scripts/test.sh
./scripts/build.sh
./scripts/flash.sh akeman
```

- 完整验证清单与实测台账：[docs/verification.md](../docs/verification.md)
- 协议代码生成规则：[docs/protocol.md](../docs/protocol.md)
