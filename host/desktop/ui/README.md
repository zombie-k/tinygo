# `host/desktop/ui/` — 零 Qt 门控矩阵与脏刷新原生 Qt 控件

## 1. 职责边界

- **负责**：驾驶舱全部 UI 渲染与交互状态推导，将**纯逻辑权限/能力门控（`gating.py`）与样式常量（`theme.py`）**从 Qt 控件彻底解耦，确保主窗体按 `(rx_seq, dirty_bits)` 增量刷新、零每帧 QColor 分配、零每键建线程风暴，并通过独立插件 `voice_bar.py` 挂载可选语音状态栏。
- **不负责**：底层通信与协议解析（归 [host/desktop/session.py](../README.md)）及语音 NLU/校验逻辑（归 [host/desktop/voice](../voice/README.md)）。

## 2. 目录与文件图谱

| 文件 | 线程上下文 / Qt 依赖 | 职责说明 |
| :--- | :---: | :--- |
| `gating.py` | 任意线程 / **零 Qt** | 单一真相源 `ui_control_matrix()`、`caps_ui_state()`、`vision_ui_state()`、循迹误差与 5/17 点关键点过滤 |
| `theme.py` | 任意线程 / **零 Qt** | 深色主题 QSS、模式/视觉徽章配色、日志标签与骨架连线常量 |
| `qt_compat.py` | Qt 主线程 | PySide6 / PyQt5 统一枚举与信号兼容层 |
| `widgets.py` | Qt 主线程 | 预分配画笔/颜色的脏门控 QPainter 控件：`JoystickPad`、`ChassisCanvas`、`ScopeCanvas`、`VisionCanvas` |
| `tabs.py` | Qt 主线程 | 显式依赖注入的各控制/标定/Auto-Tune/视觉/日志标签页构造器 |
| `voice_bar.py` | Qt 主线程 | 独立可选语音状态栏插件（输入框、V 键 5 重防呆按住说话、取消、自动武装、TTS 开关与 3 段追踪条） |
| `main_window.py` | Qt 主线程 | 精简主窗体：脏位分区刷新、单命令工作线程高优归零槽、滑块回显锁与快捷键调度 |

## 3. 核心 UI 不变量与控件约定

| 不变量 / 控件 | 精确行为 |
| :--- | :--- |
| `ui_control_matrix()` 急停规则 | `stop` 按钮在 `connected or autotune.running` 时恒返回 `(True, ...)`，绝不在调参期间禁用 |
| `JoystickPad` 禁用文案 | 显式区分“未连接”“视觉追踪接管中”“Auto-Tune 运行中”，杜绝断开时误报视觉接管 |
| `VisionCanvas` | 预分配 `QPen`/`QColor` 零每帧分配；直接渲染 Relay v2 `VisionMeta`（`decision`/`cmd`/`Box`/5&17 关键点、`PAUSED`/`BLOCKED` 状态） |
| `ChassisCanvas` | 渲染 Protocol v2 独立前轮转角 `steer_deg`、`distance_mm==0` 无效态与 5 路循迹灯 |
| 滑块防回弹 | 写入期间通过 `session.is_echo_locked(key)` 锁定遥测回显覆盖 |

## 4. 增量脏刷新与按键调度流

```mermaid
flowchart LR
  Timer["Qt 定时轮询"] --> Dirty["session.consume_dirty() -> (rx_seq, dirty_bits)"]
  Dirty -->|无变化| Idle["零重绘 (休眠省 CPU)"]
  Dirty -->|有新遥测/帧/日志| Paint["仅刷新对应脏分区 (Chassis / Scope / Vision / Cards)"]
  Key["松键 / 松摇杆"] --> Worker["单命令工作线程 _urgent_cmd 高优归零 (零新建 OS 线程)"]
  Space["Space / STOP"] --> EStop["同步中断 Voice/PTT/AutoTune + 直发 System.Stop"]
```

## 5. 对外接口与软依赖边界

- `scripts/test.sh` 第 9 步通过拦截 `PyQt*`/`PySide*` 导入强制验证 `gating.py` 与 `theme.py` **100% 零 Qt 依赖**。
- `main_window.py` 仅在启用语音功能时按需装配 `VoiceBarPlugin`，无语音依赖时驾驶舱可独立启动。

## 6. 测试与关联文档

```bash
# 零 Qt 强门禁校验
python3 -c 'import sys; sys.path.insert(0,"host/desktop"); import ui.gating, ui.theme; print(ui.gating.ui_control_matrix({"connected":False,"autotune":{"running":True}})["stop"])'

# 离屏 Qt 渲染与控件单元测试
QT_QPA_PLATFORM=offscreen python3 -m unittest host/desktop/test_ui_offscreen.py
```

- 上级驾驶舱文档：[host/desktop/README.md](../README.md)
- 验证门禁细节：[docs/verification.md](../../../docs/verification.md)
