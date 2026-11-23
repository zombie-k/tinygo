# 最终文档残余同步：资源数字与 stop/action 语义

日期：2026-11-23
范围：仅文档/提示词（`README.md`、`CLAUDE.md`、`AGENTS.md`、`docs/`、
`.claude/`、两车 README、`.superpowers/comment-audit/`）；未修改代码或测试。

## 最终尺寸（HEAD 实测）

`tinygo build -target=bluepill -size short`，TinyGo 0.44.0：

| 固件 | code | data | bss | Flash | RAM | Flash 余量 |
|------|-----:|-----:|----:|------:|----:|-----------:|
| AkeMan | 33,140 | 1,796 | 2,520 | **34,936** | **4,316** | **28,064** |
| Arcade | 29,348 | 1,796 | 2,520 | **31,144** | **4,316** | **31,856** |

RAM 余量两车均为 7,972B。所有 live 引用已替换；`docs/requirements.md`
的 1.4 变更行保留旧数字并明确标注“历史，资源数字已被 1.5 取代”。

## 已同步事实

- **ApplyDrive 写点**：统一为“`ApplyDrive` 是唯一电机驱动写入点；舵机由
  `ApplyDrive`（安全/控制帧）、`ApplyAction`（主机延迟动作）与构造初始化
  写入”。涉及两车 README、`.claude/rules`、`docs/analysis.md` §3.2、
  `docs/implementation.md` §10。
- **动作批门控**：Stop 赢过整批，含被接受的 Stop 时丢弃本批全部动作
  （包括 Stop 之后帧追加的动作，不只更早帧）；重复 Stop/SELECT 同样跳过；
  `prevArmed/prevMode` 在 `comm.HandleBatch` **之前**捕获，因此同拍 host
  `SetMode/SetReady` 与 PS2 状态变化也整批跳过动作；`SuppressStart` 抑制
  同拍主机 Stop + PS2 START 重新武装。涉及两车 README、`.claude/rules`、
  `docs/implementation.md` §7.2、`docs/requirements.md` FR-COMM-13、
  `AGENTS.md`。
- **FailsafeModeChange**：标明为保留/仅控制 API 与测试兜底可达；生产 host
  `SetMode` 对 >3 返回 `BAD_PARAM` 且不改状态，PS2 只产生合法模式。更新
  FR-SAFE-08、FR-SAFE-11、模式 FSM、OI-16、`.claude/rules`、SKILL、两车
  实现文档。
- **源引用**：`docs/implementation.md` §10 的 `comm/commander.go:*`、
  `akeman/hardware.go:*`、`arcade/hardware.go:*` 行号改为当前文件/函数名。
- **GUI**：requirements 1.5 记录 GUI Link 按钮为 Link+Arm 一键。
- `.superpowers/comment-audit/final-sync.md` 更新为最终数字并注明 pre-comm
  捕获变更；`docs-sync.md` 的历史横幅指向最新终审数字。

## 验证

```bash
grep -RIn '34,776\|34776\|31,240\|31240\|28,224\|28224\|31,760\|31760\|PIDerr\|不持久\|唯一电机/舵机写点' \
  README.md CLAUDE.md AGENTS.md docs .claude firmware host | grep -v docs/superpowers
# 仅 docs/requirements.md:716 的 1.4 历史行（已明确标注被 1.5 取代）

grep -RIn '只丢弃更早\|接受并回 OK\|更早的动作\|舵机由构造与 `ApplyAction` 写' \
  README.md CLAUDE.md AGENTS.md docs .claude firmware host | grep -v docs/superpowers
# 无输出

git diff --check
# 无输出

tinygo build -target=bluepill -size short -o /tmp/akeman-docs.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade-docs.elf ./firmware/arcade
# exit 0；尺寸见上表
```

未运行实车验证；本次不声称任何实车结论。未使用子代理。
