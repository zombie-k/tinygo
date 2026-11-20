# AGENTS.md — 给 Cursor / Claude Code / 其他 Agent

你在仓库 `github.com/zombie-k/tinygo` 中工作。优先阅读根目录 `CLAUDE.md`。

## 任务切入点

任何固件任务从这里开始：

- `app/stm32/akeman/car.go`
- `app/stm32/arcade/car.go`

然后只追踪真实 import 链。实验代码路径（`test/`、`terminal/`、`xiangqian5/`、`stm32/`）仅作参考或单测，默认不重构进主路径。

## 改动策略

1. 先读入口与相关 `pkg/`/`sensor/`，写清差异再改。  
2. 可共享：引脚（`pkg/board`）、舵机换算（`pkg/servoctrl`）、协议（`pkg/ioctrl`）。  
3. 不可贸然共享：避障状态机、`UpdateCarState`、模式默认值。  
4. 每改一个入口就 `tinygo build -target=bluepill` 一次。

## 输出期望

- 中文说明为主，保留英文标识符。  
- 说明改了哪个车、是否影响另一车。  
- 验证命令与 exit code 一并给出。

## Claude Code 附加结构

- 规则：`.claude/rules/stm32-firmware.md`
- 命令：`.claude/commands/build-cars.md`
