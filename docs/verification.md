# 验证记录（AkeMan / Arcade）

- 日期：2026-11-22
- 工具链：TinyGo 0.44.0 / Go 1.25.1 / Python 3（本机）
- 目标：STM32F103C8T6（bluepill），PCB V2
- 依据：设计 §13.3 的 14 项实车清单；需求 [`requirements.md`](requirements.md)

> ## ⚠️ 当前状态：**not yet real-car verified / 未实车验证**
>
> 本文所有实车项（第 6 节 14 项）均为**待执行占位**，没有在实车上验证过。
> 已完成的只有电脑侧编译、host 单元测试、静态检查，以及两车 TinyGo 构建
> 尺寸。控制方向、舵机端点、PS2 失联时序、避障效果、电源稳定性等结论
> **均未成立**。在实车逐项回填之前，不得对外声称“已调好/已验证”。

---

## 1. 环境与基线

| 项目 | 值 |
|------|----|
| 操作系统 | Linux（本机） |
| TinyGo | 0.44.0（LLVM 22.1.4） |
| Go | 1.25.1 |
| 目标 | `-target=bluepill` |
| 模块 | `github.com/zombie-k/tinygo` |
| 生产入口 | `./firmware/akeman`、`./firmware/arcade` |
| 基线版本 | 2026-11-22 工作树（Task 1–21；旧包已归档 `legacy/`） |
| 实车 | 未连接/未验证 |

## 2. 构建与测试命令

### 2.1 两车构建 / 尺寸

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
```

预期：两条命令 exit 0，并打印 `code/data/bss/flash/ram` 表。当前实测见 §3。

### 2.2 Host 单元测试

```bash
go test -count=1 \
  ./firmware/internal/control \
  ./firmware/internal/comm \
  ./pkg/protocol \
  ./pkg/textfmt \
  ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons
```

当前结果：8 个包全部 `ok`（见 §4）。

### 2.3 Host 构建与 Python 协议测试

```bash
go build ./host/ioctl ./host/pi4b ./host/gamepad
python3 -m unittest discover -s host/gui -p 'test_*.py'
```

当前结果：`go build` exit 0；Python `Ran 18 tests ... OK`。

### 2.4 格式与静态检查

```bash
gofmt -l firmware pkg host
grep -R "zombie-k/tinygo/pkg/\(board\|device\|display\|dwt\|encoder\|i2cbus\|ioctrl\|oleddma\|pid\|remote\|servoctrl\|tool\)\|zombie-k/tinygo/sensor/" firmware
grep -R "zombie-k/tinygo/legacy" firmware pkg host
```

Task 21 最终结果（2026-11-22）：

- `gofmt -l firmware pkg host` **无输出**（`pkg/oleddma` 旧包已归档，例外消除）。
- 两条 `grep` 均无输出：生产代码不导入旧 `pkg/`、`sensor/`、`legacy/`。
  `firmware/internal/drivers/oled/fb/font.go` 只有一句“字模来自旧包”的
  注释，不是 import。

### 2.5 一键脚本与目录验收

```bash
scripts/build-cars.sh     # 两车构建 + -size short
scripts/test.sh           # gofmt + 纯包/驱动测试 + host 构建 + Python 测试
scripts/flash-akeman.sh   # 烧录 AkeMan（实车）
scripts/flash-arcade.sh   # 烧录 Arcade（实车）
```

四个脚本均 `chmod +x`，内部 `cd` 到仓库根目录；`test.sh` 不构建两车（由
`build-cars.sh` 负责）。最终目录验收：

```bash
find . -maxdepth 1 -type d -not -name '.git' -not -name '.' | sort
# .claude .vscode docs firmware host legacy pkg scripts（.idea 本地未跟踪；
# .superpowers 为本机流程记录，已忽略）
grep -R "github.com/zombie-k/tinygo/legacy" firmware pkg host   # 无输出
```

`pkg/` 只剩 `protocol`、`textfmt`；根 `sensor/`、`firmware/compilecheck`
已不存在。

### 2.6 烧录（需要实车）

```bash
tinygo flash -target=bluepill ./firmware/akeman
tinygo flash -target=bluepill ./firmware/arcade
```

烧录前确认 SWD 可用、目标车已断电/复位；一次只接一辆车，避免串口混淆。

## 3. 资源记录

预算：Flash ≤ 63,000B；RAM ≤ 12,288B（12KB）。

| 固件 | code | data | bss | Flash（code+data） | RAM（data+bss） | Flash 余量 | RAM 余量 | 结论 |
|------|-----:|-----:|----:|-------------------:|----------------:|-----------:|---------:|------|
| AkeMan | 32,372 | 1,796 | 2,520 | **34,168** | **4,316** | 28,832 | 7,972 | ✅ 通过 |
| Arcade | 59,436 | 3,500 | 2,560 | **62,936** | **6,060** | **64** | 6,228 | ✅ 通过（余量极小） |

说明：

- 这是 2026-11-22 在本机实测的 TinyGo 构建产物；不是实车运行内存。
  复审修正 OLED 事务/UI 热路径/Link 锁存后复测：AkeMan +1,472B、
  Arcade +528B。
- Arcade 使用 `time.NewTicker`，ticker 的 `time.Time` 通道会拉入
  zoneinfo/格式化运行时；AkeMan 用固定 `time.Sleep` 网格避免这部分开销。
  Arcade 的 **64B** Flash 余量是当前最大资源风险（OI-10）；下一次增加任何
  字符串/日志前必须先评估，必要时改用与 AkeMan 相同的 `Sleep` 网格。
- 两车 RAM 均低于预算；但未在实车测量栈深度/中断嵌套的最坏情况。

## 4. 单元测试覆盖摘要

本次实际运行（2026-11-22）：

| 包 | `Test*` 函数数 | 结果 | 主要覆盖 |
|----|---------------:|------|----------|
| `firmware/internal/control` | 70 | ok | 混控/钳位/舵机脉宽；PID 符号/积分/Reset；循迹误差/顺序/丢线；安全门/PS2 失联/Stop/SetMode；Manual/Tracker/Auto 避障/Link；权限表 |
| `firmware/internal/comm` | 37 | ok | 权限矩阵、Stop、SetMode/SetReady、Drive/Wheel、PID/Level、舵机动作、坏长度/未知命令、同批清除驱动/动作、Link 驱动锁存、`LastDriveMs` 持久化、无分配 |
| `pkg/protocol` | 24 | ok | golden 帧、CRC8、编解码往返、坏 CRC/Tail/VER/LEN 重同步、噪声/截断、遥测布局、mailbox FIFO/溢出/并发 |
| `pkg/textfmt` | 5 | ok | Itoa/AppendItoa 正/负/0/最小 int、无分配；HexString；Clamp16 |
| `firmware/internal/drivers/oled` | 6 | ok | 伪 I2C：两次事务顺序/字节、数据/命令失败保留 dirty、Init 序列、越界页、无面板 I/O |
| `firmware/internal/drivers/oled/fb` | 12 | ok | 页布局、像素裁剪、ShowLine/ShowLineBytes 字模/边界、dirty、Page 切片、无分配 |
| `firmware/internal/drivers/servo` | 1 | ok | 脉宽→tick 钳位 |
| `firmware/internal/drivers/mpu6050` | 3 | ok | 健康标志、首次更新不积分、失败清健康 |
| `firmware/internal/drivers/ps2/buttons` | 4 | ok | 按键边沿、首次包基线、无幻影按键、低有效 |
| **合计** | **162** | **全部 ok** | 未统计语句覆盖率；以行为/边界测试为主 |
| `host/gui/test_protocol.py` | 18（Python） | ok | Python 端 golden/CRC/帧/遥测往返 |

未覆盖/仅代码审查：

- 驱动层 `machine` 外设（GPIO/I2C/TIM/中断）无法在 host 执行；
- 真实 10ms 调度、I2C 400kHz 波形、PS2 电气时序、超声回波、舵机机械端点；
- 实车电源/堵转/连续 10 分钟稳定性；
- `legacy/`（含旧 `pkg/*`、`sensor/*`）不在生产路径，不要求测试，也不保证可编译。

## 5. 电脑侧结论

| 检查 | 结果 | 证据/备注 |
|------|------|-----------|
| 两车 `tinygo build` | ✅ 通过 | 2026-11-22，尺寸见 §3 |
| Host 单元测试 | ✅ 通过 | 9 包 162 个 Go 测试 |
| Host CLI 构建 | ✅ 通过 | `ioctl`/`pi4b`/`gamepad` |
| Python 协议测试 | ✅ 通过 | 18 tests |
| 生产代码格式 | ✅ 通过 | `gofmt -l firmware pkg host` 无输出（旧包例外已消除） |
| 生产不导入旧包/legacy | ✅ 通过 | 三条 grep 无输出（旧 `pkg`/`sensor`、`legacy`） |
| 根目录布局 | ✅ 通过 | `.claude .vscode docs firmware host legacy pkg scripts`；`pkg` 只剩 `protocol`/`textfmt`；`sensor`、`firmware/compilecheck` 已删除/归档 |
| 构建/测试脚本 | ✅ 通过 | `scripts/{build-cars,test,flash-akeman,flash-arcade}.sh` 均 `chmod +x` |
| 协议 golden/CRC | ✅ 通过 | `AA 55 01 01 00 01 2A 00 0C ED`、`CRC8("123456789")=0xF4` |
| 资源预算 | ✅ 通过 | Flash 34,168/62,936；RAM 4,316/6,060 |
| **实车功能/安全** | **❌ 未验证** | 见 §6；没有一项实车通过记录 |

## 6. 实车清单（设计 §13.3，14 项）

> 以下每项都需要在实车上执行并回填。结果列只允许填“通过 / 失败 / 未执行”，
> 不得凭代码审查填“通过”。每条至少记录：日期、车（AkeMan/Arcade）、
> 电池电压、现象/数据、后续动作。

| # | 检查项 | 方法/判据 | 结果 | 现象/数据 | 后续动作 |
|--:|--------|-----------|------|-----------|----------|
| 1 | 上电、LED、OLED、UART boot 日志；DWT/PS2/MPU 初始化结果 | 上电看 LED 翻转 6 次；串口 115200 看日志；OLED 8 行；记录 DWT/PS2/MPU 状态 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 2 | PS2 连接/断开；START arm/disarm；SELECT 急停；失联停车与重新 arm | 插拔手柄；按 START/SELECT；行驶中拔接收器，计时到停车；重插后按 START | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（目标：约 150ms 内停车/disarm） | 待填 |
| 3 | Manual 前进/后退/左转/右转；level 逐级；低速转向是否有效；IR 限速 | 每档 level 测试；低速打满方向；遮挡左/右 IR 看是否限到 30 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 4 | Tracker 直行/左弯/右弯/丢线（搜索/停车）；PID 不振荡 | 直线/弯道/移走线；观察 `E:`（AkeMan）/`PIDerr:`（Arcade）、停车/搜索；确认不左右摆 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（先确认 `LineOrder`） | 待填 |
| 5 | 超声波距离与实际对比；4m/无效回波 | 卷尺对比 0.2/0.5/1/2/4m；遮挡/无回波看 `--`/`0xFFFF` | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 6 | 避障：左/右/双侧 IR、正前 35cm、四向扫描、45/90/180 转向、Tank vs Arc 对比、冷却 | 逐项放置障碍；计时扫描（约 1.1–1.2s）；记录转向角度/超时；对比 Tank/Arc | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（先标定 `YawSign`） | 待填 |
| 7 | MPU 偏航标定：右转符号、90° 误差、无 IMU 时间兜底 | 手动右转看 yaw 增减；转 90° 对比实际；拔 MPU 只靠超时 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（记录 `YawSign`） | 待填 |
| 8 | Link：上位机驱动、锁存、500ms 超时、PS2 退出 | `ioctl mode link` + `arm 1` + 一次 `drive` 后停止发送：车应保持最后速度到 500ms 超时；再验证 `stop` 立即停车；按 L1/L2/Square/SELECT | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（最后驱动锁存到 500ms/Stop/模式切换） | 待填 |
| 9 | 遥测与 OLED 一致；协议错误帧不影响控制 | 对比遥测 mode/flags/距离/line/enc 与 OLED；注入坏 CRC/噪声帧 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 10 | 连续运行 10 分钟：无复位、无 I2C 挂死、无 PS2 掉线不恢复 | 10 分钟循环行驶/避障；观察串口/OLED/LED；记录复位/卡死 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 11 | 两车分别烧录，互不影响 | 先烧 AkeMan 测，再烧 Arcade 测；确认串口/行为不串 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 12 | 无 PS2 上电：UI 显示 DISARMED 而非 failsafe；主机可进入 Link、SetReady(true) 驱动、Stop 急停、500ms 超时退出并 disarm | 不接手柄上电；`ioctl mode link`、`arm 1`、`drive`、`stop`；停止驱动等 500ms | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 13 | 主机权限：非 Link 且 armed 时 SetPID/SetLevel/舵机返回 4/5；System.Stop 始终生效；PS2 SELECT 始终急停 | 手柄 arm 后发 `pid/level/servo`；各状态发 `stop`；按 SELECT | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（期望 BUSY/NOT_ARMED） | 待填 |
| 14 | PS2 快速读取：单次 ≤5ms；拔掉手柄约 150ms 内停车；重新连接后必须按 START 才能 arm；armed 时不会触发 reconfig 长阻塞 | 示波器/GPIO 测单次读；拔手柄计时；重插后直接尝试驱动；armed 时观察无长阻塞 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |

### 6.1 建议的测试顺序

1. 先做第 1、2、3 项：确认上电、安全/arm、手动基本可控。
2. 第 5、7 项：超声/MPU 标定，为 Auto 做准备。
3. 第 4 项：循迹 `LineOrder`/PID。
4. 第 6 项：避障（依赖 5/7）。
5. 第 8、12、13、14 项：Link/权限/PS2 时序。
6. 第 9、10、11 项：一致性、长稳、两车隔离。
7. 每项失败时先记录**现象和参数**，不要同时改多个参数；修完重跑该项及
   相关回归项。

## 7. 回归记录模板

每次修改后追加一条：

```text
日期：
车：AkeMan / Arcade
提交：
构建：tinygo build exit=?；Flash=? / RAM=?
Host 测试：go test ... ?；Python：?
实车项：
  #1 ... 通过/失败/未执行；现象：
  #2 ...
结论：
后续：
```

## 8. 已知未验证项与风险

| 风险 | 影响 | 当前缓解/待办 |
|------|------|----------------|
| 全部实车项未验证 | 方向/时序/参数可能不符 | 逐项执行 §6，结果回填；不声称已调好 |
| Arcade Flash 仅余 64B | 后续任何改动都可能超预算 | OI-10：下一次功能变更前改用 `Sleep` 网格（预计释放 ticker 运行时） |
| I2C 400kHz 线长/上拉 | OLED/PCA/MPU 异常、总线挂死 | 有界事务；显示 5 次失败关闭；必要时降到 100kHz |
| PS2 失联 disarm 后需重新 START | 操作不便 | `StopOnLinkLoss` 可配；实车确认（OI-03） |
| 避障扫描约 1.1–1.2s | 快速障碍反应慢 | `ScanSettleMs` 可调；无 1s/10s 硬超时（OI-11） |
| MPU 偏航符号/漂移 | 转向结束不准 | `YawSign` 标定；无 IMU 时间兜底 |
| 无看门狗 | 主循环卡死无法自动复位 | 未实现；10 分钟测试覆盖；是否加 IWDG 待定 |
| 电池/稳压器参数缺失 | 无法判断供电余量 | 需求 OI-08；实车前补录到 `hardware.md` §13 |

## 9. 相关文档

- 需求与 AC：[`requirements.md`](requirements.md)
- 实现/调参：[`implementation.md`](implementation.md)
- 协议：[`protocol.md`](protocol.md)
- 硬件：[`hardware.md`](hardware.md)
- 分析/资源基线：[`analysis.md`](analysis.md)
