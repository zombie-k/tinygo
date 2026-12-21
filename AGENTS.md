# AGENTS.md

工作树：`tinygo`（`/home/kekys/github/tinygo`），主开发分支 **`gemini/tinygo_refactor`**。

- **固件**：`firmware/app/{akeman,arcade}`（全功能双车）、`firmware/internal/apprun`（`control.Caps` 编译期裁剪底座）、`firmware/board`（`board.PCB`：`ch0` 转向 / `ch1` 声呐 / `ch2` 云台 Yaw / `ch3` 云台 Pitch + IWDG）
- **协议与车端**：`pkg/protocol`（唯一真相源 `schema.json`，禁手改 `*_gen.*`，用 `python3 scripts/gen-protocol.py --check` 校验）、`pkg/{relay,transport}`、`edge/agent`（三态视觉与异步退权）
- **视觉与仿真**：`vision/{capture,detect,follow}`（5 插件自注册 ONNX + 关键点/骨架；`cmd/preview` 纯离线无控车）、`vision/sim`
- **上位机**：`host/desktop`（统一 Qt 驾驶舱，`ui/styles.py` 零 Qt 依赖）、`host/{ioctl,bluetooth,gamepad}`
- **命名约定**：`driver`（单数）、`sonar`、`line`；PS2 `ButtonState`（`Down`/`Pressed`/`Released`），`LY/RY` 前推为正；电机 TB6612
- **总验证入口**：`./scripts/test.sh`、`./scripts/build-cars.sh`（`targets/bluepill-4k.json`）、`./scripts/flash.sh <akeman|arcade>`；交付必须附真实命令输出，禁放宽断言
- **绝对禁区**：严禁修改 `firmware/driver/ps2/playstation.go`；非明确要求不动 `firmware/driver/{oled,dwt}`；修改 `firmware/` 禁引标准库替代零分配工具（必要时 `/ponytail off`）
- **文档与忽略**：权威文档见 `docs/README.md`；禁止全量读取 `legacy/`、`vision/models/`、`vision/sim/sim3d.html` 及 `.onnx`/`.elf`/`.bin` /`__pycache__/`
