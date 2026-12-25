# `host/desktop/voice/` — 离线中文语音控制与安全门控管线

## 1. 职责边界

- **负责**：实现全离线中文口语/文本控车管线，涵盖本地静音门控与 CPU SenseVoice ASR、文本归一化与 15s 短程上下文、0ms 确定性规则快轨（覆蓋 95%+ 常见/查询/急停指令）、固定 Prompt 可中断 Ollama LLM 规划器、统一前置+双向主体+虚拟状态安全校验器、纯宏步骤执行器（定角/定距直调 STM32 100 Hz 原语）与克制音/语反馈。
- **不负责**：Qt 界面状态栏绘制（归 [host/desktop/ui/voice_bar.py](../ui/README.md)）与底层串口/UDP 通信（归 [host/desktop/session.py](../README.md)）。

## 2. 目录与文件图谱

| 文件 | 线程与软依赖 | 职责说明 |
| :--- | :---: | :--- |
| `policy.py` | 任意线程 / 零依赖 | 唯一策略真相源：车型 Pitch 中位（AkeMan `75°`/Arcade `80°`）、右手系约定、主体词表、`VoiceLimits` 硬限幅、Failsafe 专用清锁口令与固定 `SYSTEM_PROMPT` |
| `nlu.py` | 纯函数 + 锁保护上下文 / 零依赖 | 全角/同音纠偏/数词归一化、15s `ShortTermContext` 与 0ms 分句槽位规则解析（最高优先急停、清锁、9 类只读查询、全量 op） |
| `validator.py` | 任意线程 / 零依赖 | 统一 `check_pre_llm_gate()` 前置 0ms 拦截 + `SafetyValidator.validate()`（参数/双向主体守卫/虚拟状态推演/硬限幅） |
| `planner.py` | 工作线程 / 纯 stdlib | `CommandPlanner` 协议与零依赖 `OllamaPlanner`（固定 Prompt 保 KV-cache 100% 命中、`abort_inflight()` 套接字级即时中止） |
| `runner.py` | 独立执行线程 / 零依赖 | 纯宏步骤编排器：`rotate` 直调 `CMD_CHASSIS_TURN_ANGLE`（CCW+，>180° 自动分段防 `int16` 溢出）、`drive_dist` 直调 `CMD_CHASSIS_DRIVE_DIST` |
| `query.py` | 任意线程 / 零依赖 | 0ms 本地 9 类只读状态问答格式化器（零写动作） |
| `asr.py` | 工作线程 / 惰性软依赖 | 纯 stdlib `AudioGate` + PTT 录音（`sounddevice`/`arecord` 回退）+ 惰性 CPU `sherpa-onnx` SenseVoice ASR |
| `feedback.py` | 独立播放线程 / 软依赖 | 纯 stdlib WAV 提示音（默认开）+ 克制离线 TTS（默认关，仅播只读答案与拒答/中止原因） |
| `controller.py` | 门面（纯函数 + 后台线程） | 暴露统一无副作用纯函数 `plan_and_validate()`（兼供 `eval-voice-nlu.py`）与 `VoiceController`（PTT 不打断在途队列、`_submit_gen` 代际防脏写） |
| `eval_cases.json` | 静态测试集 | 132 条分层回归评测用例（涵盖急停、口语赘词、ASR 同音、主语陷阱、复合指令、只读问答、上下文追问、闲聊与状态门控） |

## 3. 安全红线与硬限幅摘要

| 安全机制 | 精确约束 |
| :--- | :--- |
| 硬安全限幅 (`VoiceLimits`) | 前进油门 ≤`45%`、倒车 ≤`30%`（≤`2.0s`）、单步 ≤`5.0s`、总驾驶 ≤`10.0s`、最多 `5` 步、旋转 ≤`45%` |
| Failsafe 清锁隔离 | 专用清锁口令（如“确认安全清除故障并武装”）**仅限规则层产出**，严禁 LLM 生成 `clear_failsafe` |
| 双向主体守卫 | 杜绝“云台左转”误动底盘或“车身左转”误动云台；AkeMan/Arcade 无对应硬件能力时前置 0ms 拦截 |
| 旋转符号对齐 | 左转 CCW `delta_cdeg = +deg*100`，右转 CW `delta_cdeg = -deg*100`，交由 STM32 100 Hz 本地闭环收口 |

## 4. 离线语音处理管线

```mermaid
flowchart LR
  Mic["AudioGate + SenseVoice ASR (或文本输入)"] --> Norm["nlu.py: 归一化 + 15s 上下文"]
  Norm --> Gate["validator.py: check_pre_llm_gate (0ms)"]
  Gate -->|急停/清锁/查询/常见指令| Rule["Rule NLU (0.1ms, 95.45% 零 LLM 覆盖)"]
  Gate -->|复杂长尾| LLM["OllamaPlanner (固定 Prompt + 套接字可中断)"]
  Rule --> Val["SafetyValidator (静态+双向主体+虚拟状态+硬限幅)"]
  LLM --> Val
  Val --> Run["runner.py -> STM32 TurnAngle / DriveDist / Drive / Gimbal"]
```

## 5. 对外接口与关键不变量

- `plan_and_validate(text, snapshot, ...)` 是无副作用纯函数，为实车运行与 `tools/eval-voice-nlu.py` 共享的唯一管线入口。
- 按下 PTT 录音绝不打断正在执行的语音动作队列，仅在新有效写指令通过校验后才取消旧队列切换；急停指令随时无条件抢占。

## 6. 测试、评测与关联文档

```bash
# 132 用例离线语音 NLU 规则层回归（准确率 100%，4 项安全门禁全绿）
python3 tools/eval-voice-nlu.py --mode rules-only

# 语音模块单元测试
python3 -m unittest host/desktop/test_voice.py

# 无头离线仿真语音/文本 CLI 体验
python3 host/desktop/voice_cli.py --demo --auto-arm --cmd "原地左转90度" --cmd "云台平视"
```

- 离线语音完整架构与评测报告：[docs/voice-pipeline.md](../../../docs/voice-pipeline.md)
- SenseVoice 模型下载与 SHA-256 校验：[tools/README.md](../../../tools/README.md)
