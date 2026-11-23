# app/stm32 — 正式小车固件入口

| 目录 | 说明 |
|------|------|
| `akeman/` | AkeMan：手动 / 循迹 / 自动避障 + MPU + 编码器 |
| `arcade/` | Arcade：手动 / 循迹为主 |
| `akeman/_bak/` | 历史 `car.go` 备份，勿当作入口 |

```bash
tinygo build -target=bluepill ./app/stm32/akeman
tinygo build -target=bluepill ./app/stm32/arcade
```

共享引脚：`pkg/board`；共享舵机：`pkg/servoctrl`。更多见仓库根 `CLAUDE.md` 与 `docs/stm32-project/`。
