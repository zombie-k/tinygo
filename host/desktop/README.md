# host/desktop — TinyGo STM32 双车 Tkinter 上位机

本目录是 canonical 上位机（替代 `host/gui` 的历史分散脚本），按
`firmware/comm` 与 `pkg/protocol` 的**当前 v1 协议**实现。依赖：
`tkinter`（Python 系统包）、`pyserial`、`matplotlib`。

## 重要：Ubuntu / conda 中文字体

**conda 自带的 `libtk` 通常未链接 `libXft`/`libfontconfig`**，所以：

```bash
# 即使用 FONTCONFIG_FILE，也仍然是：
[]   # font.families() 里没有 Noto
# 请求 Noto Sans CJK SC 会静默回退到 fixed → 又小又糊
```

`app.py` 只钉 `Noto Sans CJK SC` + 字号，不再做 fontconfig 探测。请用
**系统 Python**，并把依赖装到本目录 `_pydeps/`（已 gitignore）：

```bash
sudo apt install python3-tk fonts-noto-cjk
/usr/bin/python3 -m pip install -t host/desktop/_pydeps -r host/desktop/requirements.txt

# 推荐启动方式
./host/desktop/run.sh
# 或（conda 的 python3 也会自动 re-exec 到 /usr/bin/python3）
python3 host/desktop/main.py

# 验证字体（应看到 family=Noto Sans CJK SC）
./host/desktop/run.sh --font-check
```

字号默认 14；可调：

```bash
TINYGO_UI_FONT_SIZE=16 ./host/desktop/run.sh
```

## 运行

```bash
./host/desktop/run.sh
./host/desktop/run.sh --port /dev/rfcomm0 --baud 115200
./host/desktop/run.sh --list-ports
./host/desktop/run.sh --self-test
./host/desktop/run.sh --font-check
```

Linux 蓝牙串口通常为 `/dev/rfcomm0`。推荐用统一蓝牙工具扫描/配置/绑定：

```bash
python3 host/bluetooth/btctl.py --help
python3 host/bluetooth/btctl.py ports
```

Windows 串口为 `COMx`，在界面中刷新选择即可。

## 界面

- **连接**：串口选择/刷新、115200、连接状态、TX/RX/ERR 统计。
- **状态**：模式、Armed、PS2、Link、距离、实际轮速（counts/s）、偏航、
  五路循迹掩码。
- **驾驶**：油门/转向、UART Link、模式/Armed、急停。
- **调参**：循迹 PID、速度环 PID、闭环、最大脉冲、遥测。
- **舵机/传感器**：转向/声呐云台、读传感器。
- **监视/日志**：帧日志、CSV。
- **曲线**：速度 L/R、距离、偏航。

## 与固件的协议对应

见仓库 `docs/protocol.md`；本程序只影响当前开机周期参数，是否掉电保存
取决于各车 `config.go`。
