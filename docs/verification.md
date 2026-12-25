# 全栈验证门禁、实测体积台账与实车验收指南

> 本文档是全栈自动化测试门禁、最新实测双车固件资源台账（Flash / RAM / 栈帧 / LLVM DCE）及实车安全验收步骤的唯一真相源。所有数据均来自本仓库实测命令输出。

## 1. 全栈自动化门禁总览（`./scripts/test.sh`）

在工程根目录执行 `./scripts/test.sh` 按顺序运行全部 **12 步** 自动化门禁（任一步失败立即中止）：

| 步骤 | 门禁内容 | 校验目标与红线 |
| :---: | :--- | :--- |
| `1` | `gofmt -l firmware pkg edge host vision` | 全仓 Go 代码格式零差异 |
| `2` | `./scripts/check-isolation.sh` | 扫描全仓文本文件，0 越界 `../`、0 宿主机绝对路径；6 个锁定驱动/OLED 核心文件 SHA-256 逐字节一致；OLED 129B 单页 DMA + 单缓冲 + `.rodata` 字库核验通过 |
| `3` | `python3 scripts/gen-protocol.py --check` | `pkg/protocol/schema.json` 与 Go/Python 三端生成文件 100% 同步 |
| `4` | `go test -count=1`（核心控制/协议/中继/边缘/视觉/CLI） | 含 `AllocsPerRun == 0` 零分配断言与 100 Hz 机动仿真 |
| `5` | `go test -count=1`（7 个主机可测固件驱动包） | `motor`/`servo`/`mpu6050`/`ps2`/`sonar`/`line`/`i2cbus` 全绿 |
| `6` | `go test -race -count=1`（7 个并发核心包） | `protocol`/`relay`/`transport`/`edge/agent`/`capture`/`detect`/`follow` 零数据竞争 |
| `7` / `7b` | `go build` + 可选 `-tags ort` 编译与检测单测 | `edge/agent`、`host/ioctl`、`simstep`（有 `opencv4` 或 `ORT_CHECK=1` 时加测 `preview` 与 `detect`） |
| `8` | `python3 -m py_compile` | 全部 Python 模块语法无错 |
| `9` | 零 Qt 强门禁（拦截 `PyQt*`/`PySide*`） | `ui/gating.py` 与 `ui/theme.py` 严格零 Qt 依赖，且 Auto-Tune 期间急停恒为可用 |
| `10` | `main.py --self-test` & `btctl.py --self-test` | Protocol v2 帧/24B 遥测/7B Status/机动/Relay v2 媒体帧/蓝牙计划离线自检全绿 |
| `11` | `QT_QPA_PLATFORM=offscreen` Python 全量单测 | `host/desktop`（26 个用例，0 skip）+ `host/bluetooth`（5）+ `vision/sim`（7）全绿 |
| `12` | `python3 tools/eval-voice-nlu.py --mode rules-only` | 132 用例准确率 `100.00%` + 4 项安全硬门禁全绿 |

> 补充单测：`go test -count=1 ./firmware/runtime` 可额外验证 `UARTTxRing` 与 `SonarFilter` 纯 Go 主机测试（3 组 `Test*`）。

## 2. 最新实测固件体积、栈帧与单测台账

### 2.1 双车 TinyGo 固件体积与编译期 DCE 实测（`./scripts/build.sh`）

目标配置：`targets/bluepill-4k.json`（Flash 硬红线 `≤ 63,000 B`，静态 RAM 硬红线 `≤ 12,288 B`）：

| 固件目标 | `.text` | `.data` | `.bss` | **实测 Flash** | Flash 剩余 | **实测静态 RAM** | 静态 RAM 剩余 | `App.Run` 栈帧 | LLVM DCE 核验 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **`akeman.elf`** | `44,364 B` | `1,816 B` | `4,360 B` | **`46,180 B`** | `16,820 B` | **`6,176 B`** | `6,112 B` | **`816 B`** (`0x330`) | 保留 `control.TurnPulseUs` |
| **`arcade.elf`** | `43,260 B` | `1,816 B` | `4,360 B` | **`45,076 B`** | `17,924 B` | **`6,176 B`** | `6,112 B` | **`800 B`** (`0x320`) | **`TurnPulseUs` 0 符号（真裁剪）** |

### 2.2 全栈自动化测试规模实测

| 维度 | 实测统计 | 说明 |
| :--- | :--- | :--- |
| **Go 单元测试** | **20 个有测试包 / 93 个顶级 `Test*` 用例** | 含 `firmware/control`(12)、`comm`(2)、`runtime`(3)、7 个驱动(20)、`pkg/*`(27)、`edge/agent`(6)、`host/ioctl`(3)、`vision/*`(20) |
| **Go 竞态检测 (`-race`)** | **7 个并发核心包全绿** | 覆盖 `protocol`/`relay`/`transport`/`edge/agent`/`capture`/`detect`/`follow` |
| **Go `-tags ort` 编译与检测** | **PASS** | `edge/agent`、`preview` 编译通过，`vision/detect` 5 组 `-tags ort` 单测通过 |
| **Python 单元测试** | **38 个单元测试（0 skip）+ 2 组 `--self-test`** | `host/desktop`(26，含离屏 Qt)、`host/bluetooth`(5)、`vision/sim`(7) |
| **Voice NLU V2 回归** | **132 用例（126 评估 / 6 委派 LLM）** | 准确率 `100.00%`、零 LLM 覆盖 `95.45%`、P50 `0.10 ms` / P95 `0.18 ms`、4/4 安全硬门禁 PASS |

## 3. 实车架空与落地分步验收指南

### 阶段 A：架空台架验收（车轮必须离地！）
1. **供电与冒烟检查**：确认电机 3S 电池与 5V 舵机 BEC 共地、无短路；首次新板建议先运行 `./scripts/build.sh --examples` 并逐个烧录 `oled`/`mpu6050`/`servo`/`sonar`/`ps2`/`motor` 冒烟示例核对硬件。
2. **烧录生产固件**：执行 `./scripts/flash.sh akeman`（或 `arcade`），观察串口启动横幅、复位原因、DWT 启用与 2 秒静止 MPU6050 零偏校准完成日志。
3. **OLED 与总线稳定性检查**：确认 OLED 画面清晰无撕裂、无半屏停刷，且串口遥测 `IMU_OK=1`、`DistanceMM` 随手掌遮挡平滑变化。
4. **坐标系与极性核验**（使用 `host/desktop/main.py` 或 `host/ioctl`）：
   - 手动水平逆时针（CCW）转动车身，确认遥测 `YawCentiDeg` **正向递增**；
   - 测试云台回中：确认 AkeMan Pitch 落位 **`75°`**（Arcade **`80°`**）、Yaw 落位 `90°`；向左右测试确认逻辑 `>90°` 向右；
   - 解锁小油门（`+20%`）确认双轮均向前旋转且 `SpeedL`/`SpeedR` 为正（反向则调整 `app/*/config.go` 的 `InvertLeft`/`InvertRight` 或 `EncoderSignL`/`R`）；
   - 核验急停红线：按 PS2 `SELECT` 或 PC `Space`/STOP，立即断电停转且遥测置位 `FAILSAFE_DISARMED`。

### 阶段 B：落地动态与无线全链路验收
1. **速度环与 Auto-Tune 验收**：连接驾驶舱开启示波器，验证 50 ms 闭环启停平稳；若需重新标定电机，直接点击 Auto-Tune 确认调参期间驾驶舱画面不黑屏、红色急停按钮保持可用、完成后可导出 `config.go` 片段。
2. **100 Hz 本地闭环定角与定距验收**：
   - 在 Offboard + Armed 下发送 `turn-angle 9000`（左转 `+90°`）与 `turn-angle -9000`（右转 `-90°`），核验 AkeMan 自动回正前轮切差速原地旋转并在 `±1.5°` 内单调停稳后恢复阿克曼策略；
   - 发送 `drive-dist` 并在前方 `300 mm` 放置挡板，验证前向防撞立即中止机动（`MANEUVER_ABORTED`）。
3. **自动避障与五路循迹验收**：切换 `MODE_AUTO_AVOID` 验证 4 扇区扫描停顿充分且避障转向准确；在黑线赛道验证 `MODE_AUTO_LINE` 循迹与丢线保护。
4. **树莓派边缘视觉与离线语音验收**：
   - 启动 `car-agent`（`-tags ort`）并由驾驶舱 `udp://<pi-ip>:9000` 接入，依次切换 `stream -> detect -> track -> pc`，核验 FPV 画面叠加、控制权切换与主动/被动退权；
   - 使用语音栏按住 `V` 键（或文本输入）依次验证“前进两秒”“原地左转90度”“云台平视”“现在什么状态”及高危急停“停！”，确认全部符合安全红线。
