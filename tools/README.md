# `tools/` — 离线运维、评测与模型量化辅助工具

## 1. 职责边界

- **负责**：与核心构建链路解耦的运维/诊断/离线模型工具，包括 SenseVoice ASR 模型强校验下载、离线语音 NLU 自动化评测基准、树莓派 40-pin GPIO/串口回环诊断与 YOLO ONNX INT8 量化。
- **不负责**：固件构建、烧录与协议代码生成（归 [scripts/README.md](../scripts/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `download-asr-model.sh` | 下载 `sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17` 并强制核验 `model.int8.onnx` 与 `tokens.txt` 固定 SHA-256 |
| `eval-voice-nlu.py` | 直接复用 `host/desktop/voice/controller.py` 纯函数 `plan_and_validate()`，对 132 条中文用例执行规则/全管线评测与 4 项安全硬门禁校验 |
| `pi-gpio-check.py` | 零第三方依赖树莓派 GPIO/UART 诊断脚本，检测引脚占用、`/dev/serial0` 权限与串口回环 |
| `quantize-yolo-int8.py` | YOLO ONNX 静态 INT8 QDQ 量化与推理耗时/精度对比工具（需安装 `onnxruntime` 量化组件） |

## 3. 核心契约与数据归属

| 工具 | 关键输入 / 校验锚点 | 默认产物 / 输出 |
| :--- | :--- | :--- |
| `download-asr-model.sh` | 固定 SHA-256（`model.int8.onnx` / `tokens.txt`） | `~/.cache/tinygo-car/sense-voice/` |
| `eval-voice-nlu.py` | `host/desktop/voice/eval_cases.json`（132 用例） | 控制台汇总指标 + 可选 `--report` JSON |
| `quantize-yolo-int8.py` | FP32 `.onnx` + 校准图片目录 | INT8 QDQ `.onnx` + 精度/延迟对比报告 |

## 4. 评测与模型准备流

```mermaid
flowchart LR
  DL["download-asr-model.sh"] -->|SHA-256 强校验| Cache["sense-voice int8 本地缓存"]
  Cases["voice/eval_cases.json (132)"] --> Eval["eval-voice-nlu.py"]
  Eval -->|直接调用纯函数| PV["voice.controller.plan_and_validate()"]
  PV --> Gates["4 项安全硬门禁 (estop/hallucination/subject/pregate)"]
```

## 5. 对外接口与关键不变量

- `eval-voice-nlu.py` **不复制任何语音 NLU 管线代码**，直接导入并调用 `plan_and_validate()`，保证评测结果与实车运行态 100% 同构。
- `download-asr-model.sh` 若校验和失配立即拒绝安装并返回非零退出码；支持 `--verify-only` 仅做离线完整性核查。
- `eval-voice-nlu.py --mode rules-only` 为 `scripts/test.sh` 第 12 步硬门禁，要求准确率 `100%` 且 4 项安全门禁全绿。

## 6. 运行示例与关联文档

```bash
# 运行 132 用例离线语音 NLU 规则层回归（0ms 级，无需 Ollama）
python3 tools/eval-voice-nlu.py --mode rules-only

# 下载或校验 SenseVoice-Small int8 CPU 模型
./tools/download-asr-model.sh
./tools/download-asr-model.sh --verify-only

# 树莓派本地串口与 GPIO 健康诊断
python3 tools/pi-gpio-check.py
```

- 离线语音架构与评测指标详解：[docs/voice-pipeline.md](../docs/voice-pipeline.md)
- 全栈验证门禁：[docs/verification.md](../docs/verification.md)
