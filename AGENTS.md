# AGENTS.md

工作树：`tinygo`（`/home/kekys/github/tinygo`），当前开发/生产分支 **`gemini/tinygo_refactor_v1`**。

- 入口：`firmware/app/akeman`、`firmware/app/arcade`（全仓收口为两套全功能固件，视觉跟随回归为任意车型的 `MODE_OFFBOARD + CAP_GIMBAL`）
- 共享运行时与看门狗：`firmware/internal/apprun`（编译期 `control.Caps` 裁剪单底座、统一有界 UART1 TX、三点超声中值滤波、统一 8 行 OLED DMA 调度）、`firmware/board`（`board.PCB` 引脚与 PCA9685 `ch0` 转向/`ch1` 声呐/`ch2` 云台 Yaw/`ch3` 云台 Pitch 单一真相源 + IWDG）
- 已测勿毁：`firmware/driver/{ps2,oled,dwt}`（时序/DMA 行为）
- 包名：`driver`（单数）、`sonar`（非 ultrasonic）、`line`（非 tracking）；
  PS2 按键 API 为嵌入的 `ButtonState`：`Down` / `Pressed` / `Released`；摇杆 `LY/RY` 硬件层统一前推为正
- 协议：`pkg/protocol`（单一真相源 `pkg/protocol/schema.json`，`python3 scripts/gen-protocol.py --check` 校验）；电机 TB6612
- 视觉与仿真：`vision/{capture,detect,follow}`（`FrameSlot` 三缓冲、动态分辨率 YOLOv8n/YOLO11n/UltraFace、连续时间 PD + 二维云台 + 恒速预测 IoU 锁）、`edge/agent`（车端中枢）、`vision/sim`（`sim_core.py`/`sim3d.py`/`sim3d.html`）
- 上位机：`host/desktop/{ground_station.py,dashboard_qt.py,autotune.py,relay.py}`
- 构建/烧录/测试：`./scripts/build.sh`（统一 4KB 栈 target：`targets/bluepill-4k.json`）、`./scripts/flash.sh <path>`、`./scripts/test.sh`
- 文档真相：`docs/README.md`（canonical）；过程稿在 `docs/superpowers/`
- 旧代码：`legacy/`，禁止当权威实现
