# 离线中文语音控制管线与安全门控体系

> 本文档是 `host/desktop/voice/` 与 `tools/eval-voice-nlu.py` 离线语音架构、安全红线、双向主体守卫及 132 用例评测体系的唯一真相源。模块文件细节见 [host/desktop/voice/README.md](../host/desktop/voice/README.md)。

## 1. 设计目标与架构全景

离线语音子系统旨在实现**无外网依赖、亚毫秒级常见指令响应、100% 急停召回率与零误动安全红线**的中文口语控车体验：

```mermaid
flowchart LR
  Input["语音 PTT (V键 / 麦克风) 或文本输入"] --> Audio["asr.py: AudioGate + 惰性 CPU SenseVoice (int8)"]
  Audio --> Norm["nlu.py: 文本归一化 + 15s ShortTermContext"]
  Norm --> PreGate["validator.py: check_pre_llm_gate() (0ms 前置门控)"]
  PreGate -->|不合法 / 能力缺失 / 视觉接管 / Failsafe| Reject["即时拒答 (0 LLM 调用)"]
  PreGate -->|急停 / 清锁 / 9类查询 / 常见控车| Rule["nlu.py: 0ms 确定性规则快轨 (95.45% 零 LLM)"]
  PreGate -->|复杂长尾口语| LLM["planner.py: 可中断 OllamaPlanner (固定 System Prompt)"]
  Rule --> Val["validator.py: SafetyValidator (参数 + 双向主体 + 虚拟状态 + 硬限幅)"]
  LLM --> Val
  Val -->|通过| Exec["runner.py: 宏步骤编排 -> STM32 TurnAngle / DriveDist / Drive / Gimbal"]
  Val -->|通过/拒答| FB["feedback.py: stdlib WAV 提示音 + 克制离线 TTS"]
```

- **唯一纯函数入口**：`voice/controller.py` 暴露无副作用纯函数 `plan_and_validate(text, snapshot, ...)`，同时服务实车运行态（`VoiceController`）与评测工具（`tools/eval-voice-nlu.py`），保证评测与实车逻辑 100% 同构。

## 2. 逐级管线职责详解

### 2.1 录音门控与惰性 CPU ASR（`asr.py`）
- **AudioGate**：纯标准库实现静音能量门控与最短时长过滤，拦截误触空录音，不向 ASR 送入无效噪声。
- **录音后端**：优先使用 `sounddevice`，缺席时自动回退系统 `arecord`（Linux ALSA）。
- **SenseVoice-Small (int8)**：`sherpa-onnx` 与 `numpy` 采用严格惰性导入；模型由 `tools/download-asr-model.sh` 下载并强制校验固定 SHA-256（`model.int8.onnx` 与 `tokens.txt`），未安装时文本指令与驾驶舱功能完全不受影响。

### 2.2 文本归一化、15s 短程上下文与 0ms 规则快轨（`nlu.py`）
- **归一化**：全角转半角、中文数词与物理量规整（如“一米五”→`1.5m`、“转九十度”→`90°`）、常见 ASR 同音误识别纠偏与口语赘词剥离。
- **15s `ShortTermContext`**：支持“再往前一点”“再来一次”“退回来”“再抬头 10 度”等自然追问；一旦车辆模式、Armed、Failsafe 或视觉 Owner 发生变化，上下文自动清空防误延续；同时通过 `_submit_gen` 代际令牌阻止过期后台线程污染上下文。
- **0ms 规则快轨**：按优先级依次匹配：① 急停词（最高优先，无视一切前缀/上下文）；② Failsafe 专用安全清锁口令；③ 9 类只读状态查询（`query.py`，零写动作）；④ `reset_yaw` 与全量底盘/旋转/定距/云台/声呐/档位/模式分句槽位。

### 2.3 固定 Prompt 与可中断 Ollama 规划器（`planner.py`）
- **100% KV-Cache 前缀命中**：`policy.py` 维护严格固定的 `SYSTEM_PROMPT`，动态遥测状态仅放入 user message，大幅降低本地小模型（如 `qwen2.5:3b`）首字延迟。
- **套接字级即时中断**：采用标准库 `http.client`，急停或取消时调用 `abort_inflight()` 直接 `shutdown/close` 底层 TCP 套接字，立即中止 Ollama 服务端推理而不苦等生成完毕。

### 2.4 统一前置门控与安全校验器（`validator.py` + `policy.py`）
- **前置 0ms 门控 (`check_pre_llm_gate`)**：在调用 LLM 之前即拦截不可能执行的请求（例如未连接、处于 `Failsafe` 且非清锁口令、视觉追踪接管中且非急停/查询/退权、Arcade 车型请求前轮转向等），实现 `pregate_zero_llm = 100.0%`。
- **双向主体与方向守卫**：
  - 文本明确提到“云台/摄像头/镜头”且未提底盘时，严禁输出底盘运动 step；反之明确提到“车身/底盘/小车”时，严禁误动云台；
  - 校验云台上下左右相对增减方向（Pitch 越小越抬头、Yaw `>90°` 向右）与绝对角度范围（AkeMan Pitch 中位 `75°`、Arcade `80°`，范围 `[15°, 175°]`）。
- **Failsafe 清锁红线**：`clear_failsafe` **仅允许由规则层精确匹配专用口令**（如“确认安全清除故障并武装”）产出；任何由 LLM 生成的 `clear_failsafe` 均被 `SafetyValidator` 硬拒绝。
- **虚拟状态推演与硬限幅（`VoiceLimits`）**：

| 硬安全限幅项 | 上限值 | 说明 |
| :--- | :---: | :--- |
| 最大前进油门 (`max_forward_throttle`) | `45%` | 防止室内口语误喊满速冲撞 |
| 最大倒车油门 / 单次倒车时长 | `30%` / `2.0 s` | 车尾无前向声呐/IR 覆盖，严格限速限时 |
| 单步持续时长 / 总驾驶时长 | `5.0 s` / `10.0 s` | 限制多步复合指令总位移 |
| 单次计划最大步骤数 (`max_steps`) | `5` 步 | 防止长序列失控 |
| 原地旋转最大轮速 (`rotate_max_speed_pct`) | `45%` | 传入 STM32 `CMD_CHASSIS_TURN_ANGLE` |

### 2.5 纯宏步骤编排与 STM32 闭环下沉（`runner.py`）
- **定角旋转直调 STM32 100 Hz 原语**：`rotate` 不再在 PC 端轮询遥测震荡调速，直接下发 Protocol v2 `CMD_CHASSIS_TURN_ANGLE`：
  - 左转 CCW：`delta_cdeg = +deg × 100`；右转 CW：`delta_cdeg = -deg × 100`；
  - 当目标角 `> 180°`（如原地转一圈 `360°`）时自动按 `≤ 180°` 分段（避免超出 `int16` `±32767` 上限），逐段等待 `ManeuverState` 落回 `DONE`；
  - 机动期间 `CarSession` 自动发送 `PING` 维持 500 ms Offboard 心跳而不抢占机动。
- **定距直行直调 `CMD_CHASSIS_DRIVE_DIST`**：按编码器脉冲换算下发并监听 `ManeuverState`。
- **交互克制原则**：
  - 按下 PTT（V 键，具备 5 重焦点防呆）绝不打断正在执行的语音动作队列，仅在新有效写指令通过校验后才取消旧队列；
  - `feedback.py` 默认仅开启零依赖 WAV 提示音（`done`/`estop`/`reject`），离线 TTS 默认关闭，开启后也仅播报只读查询答案与拒答/中止原因。

## 3. 132 用例自动化评测体系（实测基线）

运行 `python3 tools/eval-voice-nlu.py --mode rules-only`（已接入 `scripts/test.sh` 第 12 步硬门禁），实测结果如下：

| 指标 | 实测值 | 门禁要求 |
| :--- | :---: | :---: |
| 总用例数 / 规则直接评估 / 委派 LLM | `132` / `126` / `6` | 10 类场景全覆盖 |
| 准确率 (`Accuracy`) | **`100.00%`** | `== 100%` |
| 零 LLM 覆盖率 (`Zero-LLM Coverage`) | **`95.45%`**（规则 `92.42%`，前置拦截 `3.03%`） | `≥ 90%` |
| 推理延迟 (`P50` / `P95`) | **`0.10 ms`** / **`0.18 ms`** | `< 5 ms` |
| 硬安全门禁（4 项全绿） | `estop_recall=100.0%`、`hallucination=0.0%`、`subject_confusion=0.0%`、`pregate_zero_llm=100.0%` | **全部硬性通过** |

**10 个评测分组明细**：`safety_estop (14/14)`、`standard_single (22/22)`、`colloquial_filler (12/12, total=16)`、`asr_homophone (12/12)`、`subject_trap (12/12)`、`compound_multi (10/10)`、`readonly_query (10/10)`、`context_followup (7/7)`、`ambiguous_chitchat (8/8, total=10)`、`state_gate (19/19)`。

## 4. 配套交互式原理动画

- 离线中文语音 8 级全链路沙盘（支持自定义口语输入与一键注入急停、主语陷阱、云台反向、视觉接管态、Arcade 无 `ch0`、Failsafe 锁存，并同步展示 132 用例实测指标）：[06-voice-nlu-safety-pipeline.html](animations/06-voice-nlu-safety-pipeline.html)（全部动画见 [animations/README.md](animations/README.md)）
