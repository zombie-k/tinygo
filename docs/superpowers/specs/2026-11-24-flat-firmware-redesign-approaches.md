# Approaches: 扁平化固件重构（待选型）

- 日期：2026-11-24（Asia/Shanghai）
- 仓库：`/home/kekys/github/tinygo.bak` 分支 `cursor/tinygo_refactor` @ `7235bc5`
- 状态：待用户选型（brainstorming，尚未写完整 design / plan）

## 回放需求

当前从 tinygo-claude 拷来的分层（`control` 十九个文件、`comm` 大指挥官、`akeman` 的 hardware/ui/config 再套一层）封装过重、拆太碎、调用链深，不好读、也不好测。希望按可理解、可测的原则重做：不过度封装、不过度设计；驱动要有完整测试例程（主机单测 + 可烧录示例）。

## 现状要点

| 区域 | 现状 | 问题 |
|------|------|------|
| `firmware/internal/control` | ~19 文件 / ~3900 行 | mode/safety/link/manual/tracker/line/speed/avoid 切太碎 |
| `firmware/akeman` | main + config + hardware(708) + ui | hardware 成上帝对象，嵌套 control+comm |
| `firmware/internal/comm` | commander ~765 + 测试 1290 | 命令表过厚 |
| drivers（历史） | 曾：oled + oleddma + fb；ps2/buttons 子包 | 双 OLED 路径、子包偏多；**落地见 2026-11-24 设计 As-built：仅 `driver/oled`，`ButtonState` 并入 ps2** |

已验证要保留的能力：TB6612、PS2 时序、oled/DWT、避障语义修复、电机 Calib、`tinygo build -target=bluepill`。

> **落地说明（2026-11-24）：** 选型 B 已实现；包名为 `firmware/driver`（单数），
> OLED 仅 DMA 路径，超声/循迹为 `sonar`/`line`。详见同目录设计稿 **As-built**。

## 方案

### A — 两车几乎独立（最扁）

每车一个目录（`firmware/akeman`、`firmware/arcade`），逻辑主要在 `main.go` + 薄 IO；共享 `pkg/protocol` 与扁平 `firmware/driver/*`。

- 优点：读一条调用链就能懂一辆车；改行为不绕包。
- 缺点：两车重复（安全武装、UART、OLED）会变多；协议/驱动仍可共享。
- 适合：优先「打开文件就能改车」。

### B — 扁平共享 + 薄车入口（推荐）

```
firmware/
  drivers/     # 每外设一包：纯逻辑可 go test + examples/ 可烧录
  car/         # 2～3 个文件：state.go（武装/模式/混控/速度环）+ avoid.go（+ test）
  protocol/    # 或保留 pkg/protocol：帧编解码 + 测试
  akeman/      # main.go + pins.go + ui.go（接线与主循环，无上帝 hardware）
  arcade/      # 同上，差速差异用常量/少量分支
  examples/    # 每驱动一个可烧录例程
```

合并掉：`control` 的 link/manual/tracker/line/math 碎文件；`comm` 缩成车入口里的 `handleFrame`（或单文件 `uartcmd.go`）；去掉 `oled/fb` 与 `ps2/buttons` 等过深子包（能合则合）；OLED 只留一条路径（优先已测 oleddma）。

- 优点：共享测试仍集中；车入口可读；符合「少封装、能测」。
- 缺点：比 A 多一个 `car` 包，但只有薄状态机。
- 适合：双车长期维护，又不要 claude 那套深层框架。

### C — 保留现分层，只合并文件

`control` 十九个文件捏成三个，目录骨架不动。

- 优点：改动面小。
- 缺点：嵌套与「框架感」还在，不解决理解成本。
- 结论：不推荐。

## 推荐

选 **B**。驱动包保持「一个设备 = 一个目录」，强制：`*_test.go` 覆盖纯逻辑 + `firmware/examples/<name>` 可 `tinygo flash`。控制只留状态机与避障两块；主循环留在车入口，一眼能看见 Read → Handle → Drive → OLED。

## 非目标（提案）

- 不引入 RTOS / 新协议栈 / 新硬件抽象层。
- 不为封装而封装的 interface 树。
- 不保证与 claude 目录一一对应。
